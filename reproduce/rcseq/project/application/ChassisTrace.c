#include "ChassisTrace.h"
#if CHASSIS_TRACE_ENABLE
#include "CAN_receive.h"
#include <stddef.h>

#define PRE_ROWS 100u
#define ARM_TIMEOUT_MS 60000u
enum { IDLE, ARMED, POST, FROZEN, SEALING, FINALIZING };
enum { ARM_EXIT = 1, ARM_SLOW, FREEZE, DISARM, ARM_FOLLOW_EXIT };
enum { FIRST = 1, SECOND = 2, TUNER = 4, TX_OK = 8,
       CHANGED = 16, TRIGGER = 32, AGE_UNKNOWN = 64 };

typedef char TraceSizeCheck[
    (offsetof(TraceHeader, freeze_cost) == 544 && offsetof(TraceHeader, timing_crc) == 572 &&
     sizeof(TraceHeader) == 576 && sizeof(TraceRow) == 48 &&
     offsetof(TraceImage, rows) == 576 &&
     sizeof(TraceImage) == 60600) ? 1 : -1];

volatile TraceImage g_trace;
volatile uint32_t g_trace_request;
volatile uint32_t g_trace_wheel;
volatile TraceRow *trace_active;

/* ISR publishes the edge last. Only the chassis task owns the ring. */
/* Diagnostic thresholds, not control parameters. */
#define SETTLE_MS 12u
#define WINDOW_MS 1500u
#define FB_MS 10u
volatile uint32_t trace_enabled, g_trace_rejected;
/* Single producer CAN1 RX0, single consumer chassis task. */
typedef struct { uint32_t tick, stamp, data, fault; } RcSample;
static volatile RcSample queue[16];
static volatile uint32_t write_pos, read_pos, fault_id;
static uint32_t consumed_fault, hook_sum, stack_words;
static uint32_t exit_seq, exit_stamp, exit_rx_id, exit_tick;
static uint32_t latched, latch_seq;
#ifdef TRACE_HOST
#define TRACE_TICK HAL_GetTick()
#else
extern volatile uint32_t uwTick;
#define TRACE_TICK uwTick
#endif
volatile uint32_t g_trace_heartbeat, g_trace_uptime;
static uint32_t entry, drain_cost, stack_cost, commit_cost, overflow_seen;
static uint32_t age_accounted, trial_start, trial_ms;
static uint8_t timeout_open;
enum { MODE_LEFT=1, STICK_MOVED=2, RC_LOST=4, TARGET_LATE=8, RESTART=16, TRANSLATING=32 };
void Trace_Stack(uint32_t words, uint32_t start)
{
    stack_words = words;
    stack_cost = DWT->CYCCNT - start;
    g_trace.head.stack_total += stack_cost;
    if (stack_cost > g_trace.head.stack_max) g_trace.head.stack_max = stack_cost;
}

static volatile uint32_t rx_id, last_tick, last_mode, invalid, edge_invalid, gaps;
static uint32_t armed_tick, arm_kind, seen_exit, remaining, cycle;
static uint32_t prev_begin, edge_tick, epoch, edge_time, fb_limit;
static volatile uint8_t upstream_seq;
static volatile uint32_t suspect;
static uint8_t waiting_slow, saw_fast, zero_seen;
static volatile uint32_t feedback_seq[4], feedback_tick[4];
static uint32_t copied_seq, copy_start, sample_stamp, sample_tick;
static uint8_t new_feedback, stable;

static void peak(volatile uint32_t *dst, uint32_t value)
{
    if (value > *dst) *dst = value;
}

void Trace_Feedback(uint32_t wheel)
{
    if (wheel >= 4u || !trace_enabled) return;
    g_trace.head.fb_stamp[wheel] = DWT->CYCCNT;
    feedback_tick[wheel] = TRACE_TICK;
    suspect &= ~(1u << wheel);
    ++feedback_seq[wheel];
}

void Trace_CopyBegin(void)
{
    if (trace_active) copy_start = feedback_seq[g_trace.head.wheel];
}

void Trace_CopyEnd(void)
{
    if (!trace_active) return;
    uint32_t w = g_trace.head.wheel;
    sample_stamp = g_trace.head.fb_stamp[w];
    sample_tick = feedback_tick[w];
    uint32_t current = feedback_seq[w];
    stable = current && current == copy_start && !(suspect & (1u << w));
    new_feedback = stable && current != copied_seq;
    if (new_feedback) copied_seq = current;
}

void Trace_Tuner(void)
{
    if (trace_active) {
        trace_active->flags |= TUNER;
        if (!(trace_active->flags & FIRST)) {
            trace_active->t_pid = 0;
            trace_active->target = trace_active->rpm = 0;
            trace_active->sum1 = trace_active->out1 = 0;
        }
    }
}

void Trace_IrqEnd(uint32_t bus, uint32_t start)
{
    if (trace_enabled) peak(&g_trace.head.irq_max[bus], DWT->CYCCNT - start);
}

/* Reject ambiguous data for diagnosis only. Control dispatch stays unchanged. */
void Trace_BadRx(uint32_t bus, uint32_t error)
{
    if (!trace_enabled) return;
    if (error) ++g_trace.head.rx_errors[bus];
    else ++g_trace.head.bad_source[bus];
    ++fault_id;
    suspect = 15u;
}

void Trace_Rc(uint8_t mode, uint32_t centered, uint8_t seq)
{
    if (!trace_enabled) return;
    uint32_t pos = write_pos;
    if (pos - read_pos >= 16u) {
        if (!g_trace.head.rx_overflow) g_trace.head.first_overflow_ms = TRACE_TICK;
        ++g_trace.head.rx_overflow;
        ++fault_id;
        return;
    }
    volatile RcSample *slot = &queue[pos & 15u];
    slot->tick = TRACE_TICK;
    slot->stamp = DWT->CYCCNT;
    slot->data = mode | (centered << 8) | ((uint32_t)seq << 16);
    slot->fault = fault_id;
    __DMB();
    write_pos = pos + 1u;
}

/* Account silence once per gap. Also handle queued samples older than a poll. */
static uint32_t check_age(uint32_t now)
{
    volatile TraceHeader *h = &g_trace.head;
    uint32_t age = now - (rx_id ? last_tick : armed_tick);
    if (age >= 0x80000000u) return 0;
    peak(&h->age_max, age);
    /* One-based observation ordinal, including the trailing freeze drain. */
    if (age >= 30u) g_trace.last_warning_row = h->overwritten + h->count + 1u;
    if (age >= RC_CAN_TIMEOUT_MS) g_trace.last_timeout_row = h->overwritten + h->count + 1u;
    if (age >= RC_CAN_TIMEOUT_MS) {
        if (!timeout_open) {
            ++h->timeout_count;
            timeout_open = 1;
        }
        uint32_t excess = age - RC_CAN_TIMEOUT_MS;
        if (excess > age_accounted) {
            h->timeout_ms += excess - age_accounted;
            age_accounted = excess;
        }
        if (trial_start) h->trial_flags |= RC_LOST;
    }
    return age;
}

static void consume_rc(uint32_t now, uint32_t stamp, uint32_t data)
{
    uint32_t wait = DWT->CYCCNT - stamp;
    peak(&g_trace.head.queue_wait_max, wait);
    uint8_t mode = (uint8_t)data, seq = (uint8_t)(data >> 16);
    uint32_t centered = (data >> 8) & 1u;
    check_age(now);
    timeout_open = 0;
    age_accounted = 0;
    uint32_t gap = rx_id && now - last_tick >= RC_CAN_TIMEOUT_MS;
    if (rx_id) {
        uint32_t dt = now - last_tick;
        peak(&g_trace.head.rc_max_ms, dt);
        if (dt >= 30u && !gap) ++g_trace.head.rc_short;
        uint8_t step = (uint8_t)(seq - upstream_seq);
        if (step != 1u)
            g_trace.last_warning_row = g_trace.head.overwritten + g_trace.head.count + 1u;
        if (!step) ++g_trace.head.rc_repeat;
        else if (step != 1u) ++g_trace.head.rc_seq_jump;
    }
    upstream_seq = seq;
    if (gap) ++gaps;
    /* Raw CAN switch value, not the internal chassis mode enum. */
    uint8_t exit_mode = arm_kind == ARM_FOLLOW_EXIT ? 3u : 1u;
    if (gap || mode != exit_mode || !centered) ++invalid;
    ++rx_id;
    volatile TraceHeader *h = &g_trace.head;
    if (mode != last_mode || gap || rx_id == 1u) {
        volatile uint32_t *event = h->modes[h->mode_count++ & 15u];
        event[0] = stamp;
        event[1] = rx_id;
        event[2] = data | (gap << 9);
    }
    if (mode == exit_mode && last_mode == 2u && !gap) {
        ++exit_seq;
        if (latched || h->state == POST || waiting_slow) h->status |= 8u;
        if (now - armed_tick >= ARM_TIMEOUT_MS) ++h->deadline_skips;
        else if (h->state == ARMED && (!latched || arm_kind == ARM_SLOW)) {
            if (arm_kind == ARM_SLOW) waiting_slow = 0;
            h->target_zero = h->target_restart = h->arm_delay = 0;
            h->zero_stamp = h->zero_elapsed = 0;
            h->trial_flags = h->mode_change_id = h->motion_id = h->active_cycles = 0;
            trial_start = rx_id;
            trial_ms = now;
            latched = 1;
            latch_seq = exit_seq;
            h->exit_wait = wait;
            exit_stamp = stamp;
            exit_rx_id = rx_id;
            exit_tick = now;
            edge_invalid = invalid - !centered;
        } else h->status |= 8u;
    }
    if (trial_start) {
        if (mode != exit_mode) {
            h->trial_flags |= MODE_LEFT;
            if (!h->mode_change_id) h->mode_change_id = rx_id;
        }
        if (!centered) {
            h->trial_flags |= STICK_MOVED;
            if (!h->motion_id) h->motion_id = rx_id;
        }
    }
    last_mode = mode;
    last_tick = now;
}

static void fault_sync(uint32_t id)
{
    if (id != consumed_fault) {
        consumed_fault = id;
        ++invalid;
        last_mode = 0;
    }
}

static void drain(void)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t stop = write_pos;
    peak(&g_trace.head.queue_peak, stop - read_pos);
    __DMB();
    while (read_pos != stop) {
        volatile RcSample *slot = &queue[read_pos & 15u];
        fault_sync(slot->fault);
        consume_rc(slot->tick, slot->stamp, slot->data);
        __DMB();
        ++read_pos;
    }
    fault_sync(fault_id);
    if (overflow_seen != g_trace.head.rx_overflow) {
        overflow_seen = g_trace.head.rx_overflow;
        ++g_trace.head.overflow_resets;
        if (arm_kind == ARM_SLOW && g_trace.head.state == ARMED) {
            latched = waiting_slow = 0;
            last_mode = 0;
            g_trace.head.status |= 32u;
        }
    }
    drain_cost += DWT->CYCCNT - start;
    peak(&g_trace.head.drain_max, drain_cost);
}

static void arm(uint32_t kind)
{
    volatile TraceHeader *h = &g_trace.head;
    uint32_t w = g_trace_wheel;
    trace_enabled = 0;
    for (unsigned k = 0; k < 32; ++k) {
        volatile uint8_t *extra = (volatile uint8_t *)h + 448 + 4u*k;
        extra[0] = extra[1] = extra[2] = extra[3] = 0;
    }
    timeout_open = 0;
    overflow_seen = age_accounted = trial_start = trial_ms = 0;
    suspect = 0;
    write_pos = read_pos = fault_id = consumed_fault = 0;
    latched = exit_seq = stack_words = 0;
    h->mode_count = h->pending_id = h->pending_stamp = h->rx_overflow = 0;
    h->max_hook_sum = h->stack_words = h->max_commit = 0;
    h->deadline_skips = h->rc_frames = h->pending_count = h->trigger_tick = 0;
    h->zero_stamp = h->zero_elapsed = 0;
    g_trace.last_warning_row = g_trace.last_timeout_row = 0;
    h->arm_kind = kind;
    for (unsigned k = 0; k < 16; ++k)
        h->modes[k][0] = h->modes[k][1] = h->modes[k][2] = 0;
    h->rc_max_ms = h->rc_short = h->rc_seq_jump = h->rc_repeat = 0;
    h->max_work = h->work_over = h->period_long = h->max_pid_hook = 0;
    h->settle_late = h->freeze_reason = 0;
    for (unsigned j = 0; j < 2; ++j)
        h->rx_errors[j] = h->bad_source[j] = h->irq_max[j] = 0;
    rx_id = last_mode = invalid = gaps = 0;
    for (unsigned i = 0; i < 4; ++i) {
        feedback_seq[i] = h->fb_stamp[i] = 0;
    }
    h->exit_stamp = h->exit_rx_id = h->gaps = h->rejected = 0;
    h->tx_fail = h->tx_error = h->tx_esr = h->tx_tsr = 0;
    h->max_begin = h->max_end = h->max_to_tx = h->max_period = 0;
    h->state = IDLE;
    h->count = h->next = h->overwritten = h->dropped = 0;
    h->status = h->trigger_kind = h->trigger_cycle = 0;
    h->wheel = w < 4u ? w : 0u;
    ++h->run_id;
    g_trace_sync.magic = 0x434e5953u;
    g_trace_sync.version = 1u;
    g_trace_sync.run = h->run_id;
    g_trace_sync.ctrl_count = 0;
    g_trace_sync.post_count = 0;
    g_trace_sync.edge = 0;
    g_trace_sync.closed = kind != ARM_FOLLOW_EXIT;
    arm_kind = kind;
    h->armed_ms = armed_tick = HAL_GetTick();
    seen_exit = exit_seq;
    copied_seq = feedback_seq[h->wheel];
    waiting_slow = 0;
    trace_enabled = 1;
    __DMB();
    h->state = ARMED;
}

void Trace_Init(void)
{
    g_trace.head.magic = 0x31474F4Cu;
    g_trace.head.version = 27;
    g_trace.head.header_bytes = sizeof(TraceHeader);
    g_trace.head.record_bytes = sizeof(TraceRow);
    g_trace.head.capacity = TRACE_CAP;
    g_trace.head.hclk_hz = HAL_RCC_GetHCLKFreq();
    fb_limit = g_trace.head.hclk_hz / 1000u * FB_MS;
    arm(ARM_FOLLOW_EXIT);
}

/* Reflected CRC32, same as zlib.crc32. Never scan the ring at freeze. */
static const uint32_t crc_table[256] = {
    0x00000000u, 0x77073096u, 0xEE0E612Cu, 0x990951BAu, 0x076DC419u, 0x706AF48Fu, 0xE963A535u, 0x9E6495A3u,
    0x0EDB8832u, 0x79DCB8A4u, 0xE0D5E91Eu, 0x97D2D988u, 0x09B64C2Bu, 0x7EB17CBDu, 0xE7B82D07u, 0x90BF1D91u,
    0x1DB71064u, 0x6AB020F2u, 0xF3B97148u, 0x84BE41DEu, 0x1ADAD47Du, 0x6DDDE4EBu, 0xF4D4B551u, 0x83D385C7u,
    0x136C9856u, 0x646BA8C0u, 0xFD62F97Au, 0x8A65C9ECu, 0x14015C4Fu, 0x63066CD9u, 0xFA0F3D63u, 0x8D080DF5u,
    0x3B6E20C8u, 0x4C69105Eu, 0xD56041E4u, 0xA2677172u, 0x3C03E4D1u, 0x4B04D447u, 0xD20D85FDu, 0xA50AB56Bu,
    0x35B5A8FAu, 0x42B2986Cu, 0xDBBBC9D6u, 0xACBCF940u, 0x32D86CE3u, 0x45DF5C75u, 0xDCD60DCFu, 0xABD13D59u,
    0x26D930ACu, 0x51DE003Au, 0xC8D75180u, 0xBFD06116u, 0x21B4F4B5u, 0x56B3C423u, 0xCFBA9599u, 0xB8BDA50Fu,
    0x2802B89Eu, 0x5F058808u, 0xC60CD9B2u, 0xB10BE924u, 0x2F6F7C87u, 0x58684C11u, 0xC1611DABu, 0xB6662D3Du,
    0x76DC4190u, 0x01DB7106u, 0x98D220BCu, 0xEFD5102Au, 0x71B18589u, 0x06B6B51Fu, 0x9FBFE4A5u, 0xE8B8D433u,
    0x7807C9A2u, 0x0F00F934u, 0x9609A88Eu, 0xE10E9818u, 0x7F6A0DBBu, 0x086D3D2Du, 0x91646C97u, 0xE6635C01u,
    0x6B6B51F4u, 0x1C6C6162u, 0x856530D8u, 0xF262004Eu, 0x6C0695EDu, 0x1B01A57Bu, 0x8208F4C1u, 0xF50FC457u,
    0x65B0D9C6u, 0x12B7E950u, 0x8BBEB8EAu, 0xFCB9887Cu, 0x62DD1DDFu, 0x15DA2D49u, 0x8CD37CF3u, 0xFBD44C65u,
    0x4DB26158u, 0x3AB551CEu, 0xA3BC0074u, 0xD4BB30E2u, 0x4ADFA541u, 0x3DD895D7u, 0xA4D1C46Du, 0xD3D6F4FBu,
    0x4369E96Au, 0x346ED9FCu, 0xAD678846u, 0xDA60B8D0u, 0x44042D73u, 0x33031DE5u, 0xAA0A4C5Fu, 0xDD0D7CC9u,
    0x5005713Cu, 0x270241AAu, 0xBE0B1010u, 0xC90C2086u, 0x5768B525u, 0x206F85B3u, 0xB966D409u, 0xCE61E49Fu,
    0x5EDEF90Eu, 0x29D9C998u, 0xB0D09822u, 0xC7D7A8B4u, 0x59B33D17u, 0x2EB40D81u, 0xB7BD5C3Bu, 0xC0BA6CADu,
    0xEDB88320u, 0x9ABFB3B6u, 0x03B6E20Cu, 0x74B1D29Au, 0xEAD54739u, 0x9DD277AFu, 0x04DB2615u, 0x73DC1683u,
    0xE3630B12u, 0x94643B84u, 0x0D6D6A3Eu, 0x7A6A5AA8u, 0xE40ECF0Bu, 0x9309FF9Du, 0x0A00AE27u, 0x7D079EB1u,
    0xF00F9344u, 0x8708A3D2u, 0x1E01F268u, 0x6906C2FEu, 0xF762575Du, 0x806567CBu, 0x196C3671u, 0x6E6B06E7u,
    0xFED41B76u, 0x89D32BE0u, 0x10DA7A5Au, 0x67DD4ACCu, 0xF9B9DF6Fu, 0x8EBEEFF9u, 0x17B7BE43u, 0x60B08ED5u,
    0xD6D6A3E8u, 0xA1D1937Eu, 0x38D8C2C4u, 0x4FDFF252u, 0xD1BB67F1u, 0xA6BC5767u, 0x3FB506DDu, 0x48B2364Bu,
    0xD80D2BDAu, 0xAF0A1B4Cu, 0x36034AF6u, 0x41047A60u, 0xDF60EFC3u, 0xA867DF55u, 0x316E8EEFu, 0x4669BE79u,
    0xCB61B38Cu, 0xBC66831Au, 0x256FD2A0u, 0x5268E236u, 0xCC0C7795u, 0xBB0B4703u, 0x220216B9u, 0x5505262Fu,
    0xC5BA3BBEu, 0xB2BD0B28u, 0x2BB45A92u, 0x5CB36A04u, 0xC2D7FFA7u, 0xB5D0CF31u, 0x2CD99E8Bu, 0x5BDEAE1Du,
    0x9B64C2B0u, 0xEC63F226u, 0x756AA39Cu, 0x026D930Au, 0x9C0906A9u, 0xEB0E363Fu, 0x72076785u, 0x05005713u,
    0x95BF4A82u, 0xE2B87A14u, 0x7BB12BAEu, 0x0CB61B38u, 0x92D28E9Bu, 0xE5D5BE0Du, 0x7CDCEFB7u, 0x0BDBDF21u,
    0x86D3D2D4u, 0xF1D4E242u, 0x68DDB3F8u, 0x1FDA836Eu, 0x81BE16CDu, 0xF6B9265Bu, 0x6FB077E1u, 0x18B74777u,
    0x88085AE6u, 0xFF0F6A70u, 0x66063BCAu, 0x11010B5Cu, 0x8F659EFFu, 0xF862AE69u, 0x616BFFD3u, 0x166CCF45u,
    0xA00AE278u, 0xD70DD2EEu, 0x4E048354u, 0x3903B3C2u, 0xA7672661u, 0xD06016F7u, 0x4969474Du, 0x3E6E77DBu,
    0xAED16A4Au, 0xD9D65ADCu, 0x40DF0B66u, 0x37D83BF0u, 0xA9BCAE53u, 0xDEBB9EC5u, 0x47B2CF7Fu, 0x30B5FFE9u,
    0xBDBDF21Cu, 0xCABAC28Au, 0x53B39330u, 0x24B4A3A6u, 0xBAD03605u, 0xCDD70693u, 0x54DE5729u, 0x23D967BFu,
    0xB3667A2Eu, 0xC4614AB8u, 0x5D681B02u, 0x2A6F2B94u, 0xB40BBE37u, 0xC30C8EA1u, 0x5A05DF1Bu, 0x2D02EF8Du
};
static uint32_t checksum(const volatile void *data, uint32_t length, uint32_t header)
{
    const volatile uint8_t *p = data;
    uint32_t c = 0xffffffffu;
    for (uint32_t i = 0; i < length; ++i) {
        uint8_t v = p[i];
        if (header && ((i >= 28 && i < 32) || (i >= 252 && i < 256))) v = 0;
        c = crc_table[(c ^ v) & 255u] ^ (c >> 8);
    }
    return ~c;
}

static void freeze(uint32_t reason)
{
    uint32_t start = DWT->CYCCNT;
    __DMB();
    trace_enabled = 0;
    __DMB();
    drain();
    volatile TraceHeader *h = &g_trace.head;
    h->stack_words = stack_words;
    h->rc_frames = rx_id;
    if (latched || waiting_slow) {
        h->pending_id = latched ? exit_rx_id : h->exit_rx_id;
        h->pending_stamp = latched ? exit_stamp : h->exit_stamp;
        h->pending_count = exit_seq - seen_exit + (waiting_slow ? 1u : 0u);
        h->status |= 64u;
    }
    if (g_trace.head.state == POST && seen_exit != exit_seq)
        g_trace.head.status |= 8u;
    g_trace.head.freeze_reason = reason;
    g_trace.head.gaps = gaps;
    h->freeze_ms = HAL_GetTick();
    h->age_freeze = check_age(h->freeze_ms);
    h->last_rc_ms = last_tick;
    h->last_mode = last_mode;
    h->final_drain = drain_cost;
    h->final_stack = stack_cost;
    h->final_commit = commit_cost;
    h->state = SEALING;
    uint32_t crc_start = DWT->CYCCNT;
    h->header_crc = checksum(h, offsetof(TraceHeader, freeze_cost), 1u);
    h->header_cost = DWT->CYCCNT - crc_start;
    h->freeze_cost = DWT->CYCCNT - start;
}

static void trigger(void)
{
    volatile TraceHeader *h = &g_trace.head;
    if (h->count < PRE_ROWS) h->status |= 1u;
    h->age_trigger = check_age(HAL_GetTick());
    h->trigger_cycle = trace_active->cycle;
    h->trigger_kind = arm_kind;
    trace_active->flags |= TRIGGER;
    remaining = TRACE_CAP - PRE_ROWS;
    h->state = POST;
}

void Trace_Begin(void)
{
    volatile TraceHeader *h = &g_trace.head;
    uint32_t first = DWT->CYCCNT;
    ++g_trace_heartbeat;
    g_trace_uptime = HAL_GetTick();
    if (h->state == SEALING) {
        h->final_period = first - entry;
        h->timing_crc = checksum(&h->freeze_cost, 28u, 0u);
        entry = first;
        g_trace.seal_cost = DWT->CYCCNT - first;
        h->state = FINALIZING;
        return;
    }
    if (h->state == FINALIZING) {
        g_trace.seal_period = first - entry;
        g_trace.seal_crc = checksum(&g_trace.seal_cost, 20u, 0u);
        __DMB();
        h->state = FROZEN;
        return;
    }
    uint32_t request = g_trace_request;
    if (!trace_enabled && !request) return;
    uint32_t begin = first;
    entry = begin;
    drain_cost = stack_cost = commit_cost = 0;
    if (request) {
        g_trace_request = 0;
        if (request == DISARM && h->state != POST) {
            trace_enabled = 0;
            h->state = IDLE;
            return;
        }
        if ((request == ARM_EXIT || request == ARM_SLOW || request == ARM_FOLLOW_EXIT)
            && h->state == IDLE)
            arm(request);
        else if (request != FREEZE || !trace_enabled) {
            ++g_trace_rejected;
            if (trace_enabled) ++h->rejected;
        }
    }
    if (!trace_enabled) return;
    /* Include the interval ending at a manual or timeout freeze. */
    if (!(DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) ||
        (h->count && (begin == prev_begin || begin - prev_begin >= 0x80000000u)))
        h->status |= 4u;
    if (h->count) {
        uint32_t period = begin - prev_begin;
        h->period_before_freeze = period;
        peak(&h->max_period, period);
        if (period >= h->hclk_hz / 500u) ++h->period_long;
    }
    prev_begin = begin;
    hook_sum = 0;
    uint32_t now = HAL_GetTick();
    drain();
    check_age(now);
    if (request == FREEZE) {
        h->status |= 2u;
        freeze(2u);
        return;
    }
    /* Snapshot the deadline after all earlier ISR publications.
       Allow an on-time slow candidate to finish its own bounded window. */
    if (h->state == ARMED && now - armed_tick >= ARM_TIMEOUT_MS &&
        !waiting_slow && !latched) {
        h->status |= 2u;
        freeze(3u);
        return;
    }
    if (h->state == POST && seen_exit != exit_seq) h->status |= 8u;
    trace_active = &g_trace.rows[h->next];
    trace_active->cycle = ++cycle;
    trace_active->t_begin = begin;
    trace_active->flags = AGE_UNKNOWN;
    if (h->state == ARMED && !waiting_slow && latched) {
        uint32_t seq = latch_seq;
        latched = 0;
        uint32_t stamp = exit_stamp;
        uint32_t id = exit_rx_id;
        uint32_t time = exit_tick, token = edge_invalid;
        h->trigger_tick = time;
        edge_time = stamp;
        edge_tick = time;
        epoch = token;
        if (seq - seen_exit > 1u) h->status |= 8u;
        seen_exit = seq;
        h->exit_stamp = stamp;
        h->exit_rx_id = id;
        if (arm_kind == ARM_EXIT || arm_kind == ARM_FOLLOW_EXIT) trigger();
        else { waiting_slow = 1; zero_seen = saw_fast = 0; }
    }
    peak(&h->max_begin, DWT->CYCCNT - begin);
}

void Trace_Before(float target, float rpm)
{
    uint32_t start = DWT->CYCCNT;
    if (!(trace_active->flags & FIRST)) {
        trace_active->t_pid = DWT->CYCCNT;
        uint32_t age = trace_active->t_pid - sample_stamp;
        if (stable && HAL_GetTick() - sample_tick < FB_MS &&
            age < fb_limit && age < 0x1000000u)
            trace_active->flags = (trace_active->flags & ~AGE_UNKNOWN) |
                                  (age << 8) | (new_feedback ? 128u : 0u);
        trace_active->target = target;
        trace_active->rpm = rpm;
    } else if (target != trace_active->target || rpm != trace_active->rpm) {
        trace_active->flags |= CHANGED;
    }
    uint32_t dt = DWT->CYCCNT - start;
    hook_sum += dt;
    peak(&g_trace.head.max_pid_hook, dt);
}

void Trace_After(float sum, float out)
{
    uint32_t start = DWT->CYCCNT;
    if (!(trace_active->flags & FIRST)) {
        trace_active->sum1 = sum;
        trace_active->out1 = out;
        trace_active->flags |= FIRST;
    } else {
        trace_active->sum2 = sum;
        trace_active->out2 = out;
        trace_active->flags |= SECOND;
    }
    uint32_t dt = DWT->CYCCNT - start;
    hook_sum += dt;
    peak(&g_trace.head.max_pid_hook, dt);
}

void Trace_TxResult(uint32_t stamp, uint32_t ok)
{
    trace_active->t_ret = stamp;
    peak(&g_trace.head.max_to_tx, stamp - trace_active->t_begin);
    if (ok) trace_active->flags |= TX_OK;
    else ++g_trace.head.tx_fail;
}

void Trace_Targets(const float *targets)
{
    volatile TraceHeader *h = &g_trace.head;
    if (trial_start) {
        ++h->active_cycles;
        uint32_t stamp = DWT->CYCCNT;
        uint32_t elapsed = stamp - edge_time;
        uint32_t delay = HAL_GetTick() - trial_ms;
        uint32_t late = delay > SETTLE_MS || elapsed >= SETTLE_MS * (h->hclk_hz / 1000u);
        if (targets[0] == 0.0f && targets[1] == 0.0f &&
            targets[2] == 0.0f && targets[3] == 0.0f) {
            if (!h->target_zero) {
                h->target_zero = trace_active->cycle;
                h->arm_delay = delay;
                h->zero_stamp = stamp;
                h->zero_elapsed = elapsed;
                if (late) h->trial_flags |= TARGET_LATE;
            }
        } else {
            if (targets[0] != targets[1] || targets[0] != targets[2] ||
                targets[0] != targets[3]) h->trial_flags |= TRANSLATING;
            if (h->target_zero) {
                h->trial_flags |= RESTART;
                if (!h->target_restart) h->target_restart = trace_active->cycle;
            } else if (late) h->trial_flags |= TARGET_LATE;
        }
    }
}

void Trace_End(const float *targets)
{
    volatile TraceHeader *h = &g_trace.head;
    if (!trace_active) {
        if (h->state == FINALIZING) g_trace.seal_work = DWT->CYCCNT - entry;
        if (h->state == SEALING) h->final_work = DWT->CYCCNT - entry;
        return;
    }
    uint32_t start = DWT->CYCCNT;
    if (waiting_slow && h->state == ARMED) {
        drain();
        uint32_t now = HAL_GetTick();
        uint32_t elapsed = now - edge_tick;
        uint32_t flags = trace_active->flags;
        uint32_t last = last_tick;
        if (now - last >= 0x80000000u) now = HAL_GetTick();
        if (!zero_seen && (h->trial_flags & TARGET_LATE)) {
            ++h->settle_late;
            waiting_slow = 0;
        } else if (last_mode != 1u || seen_exit != exit_seq || epoch != invalid ||
            now - last >= RC_CAN_TIMEOUT_MS || elapsed >= WINDOW_MS ||
            (flags & TUNER)) {
            waiting_slow = 0;
        } else if (targets[0] != 0.0f || targets[1] != 0.0f ||
                   targets[2] != 0.0f || targets[3] != 0.0f) {
            /* Only an old pure spin may persist briefly after the edge. */
            if (zero_seen || (h->trial_flags & TARGET_LATE) || targets[0] != targets[1] ||
                targets[0] != targets[2] || targets[0] != targets[3])
                waiting_slow = 0;
        } else {
            zero_seen = 1;
            if ((flags & 129u) == 129u && !(flags & (AGE_UNKNOWN | CHANGED)) &&
                sample_stamp - edge_time < 0x80000000u && !(h->status & 4u)) {
                if (trace_active->rpm >= 500.0f || trace_active->rpm <= -500.0f)
                    saw_fast = 1;
                else if (invalid == epoch && exit_seq == seen_exit && overflow_seen == h->rx_overflow &&
                         fault_id == consumed_fault && read_pos == write_pos) {
                    if (!saw_fast) h->status |= 16u;
                    trigger();
                    waiting_slow = 0;
                }
            }
        }
        if (!waiting_slow && h->state == ARMED) h->status |= 32u;
    }
    if (!(trace_active->flags & SECOND)) {
        trace_active->sum2 = trace_active->out2 = 0;
    }
    peak(&h->max_hook_sum, hook_sum);
    uint32_t commit = DWT->CYCCNT;
    g_trace.row_crc[h->next] = (uint16_t)checksum(trace_active, sizeof(TraceRow), 0u);
    commit_cost = DWT->CYCCNT - commit;
    peak(&h->max_commit, commit_cost);
    __DMB();
    if (++h->next == TRACE_CAP) h->next = 0;
    if (h->count < TRACE_CAP) ++h->count;
    else ++h->overwritten;
    uint32_t trace_active_begin = trace_active->t_begin;
    trace_active = NULL;
    peak(&h->max_end, DWT->CYCCNT - start);
    uint32_t work = DWT->CYCCNT - trace_active_begin;
    peak(&h->max_work, work);
    if (work >= h->hclk_hz / 1000u) ++h->work_over;
    if (h->state == POST && --remaining == 0) {
        freeze(1u);
        h->final_work = DWT->CYCCNT - entry;
    }
}

/* Independent mode/allocator rings. Only their owning task advances each cursor. */
volatile TraceSyncImage g_trace_sync;
volatile uint32_t g_trace_mode_seq;

void Trace_SyncControl(uint32_t seq_before, uint32_t seq_after,
                       float x, float y, float w, const float *targets)
{
    volatile TraceSyncImage *s = &g_trace_sync;
    if (!trace_active || s->closed) return;

    volatile TraceSyncCtrl *r = &s->ctrl[s->ctrl_count % TRACE_SYNC_CTRL_N];
    r->stamp = DWT->CYCCNT;
    r->cycle = trace_active->cycle;
    r->seq_before = seq_before;
    r->seq_after = seq_after;
    r->x = x;
    r->y = y;
    r->w = w;
    for (uint32_t i = 0; i < 4u; ++i) r->q[i] = targets[i];
    ++s->ctrl_count;
    if (g_trace.head.state == POST) {
        s->edge = g_trace.head.exit_stamp;
        if (++s->post_count == TRACE_SYNC_POST_N) s->closed = 1;
    }
}

void Trace_SyncFollow(float ref, float err, float ramped, float filtered,
                      float angle_out, float gyro_raw, float gyro_filtered,
                      float rate_out, float smooth, float x, float y, float w)
{
    volatile TraceSyncImage *s = &g_trace_sync;
    uint32_t run = s->run;
    if (!trace_enabled || s->closed) return;

    volatile TraceSyncMode *r = &s->mode[s->mode_count % TRACE_SYNC_MODE_N];
    r->stamp = DWT->CYCCNT;
    r->seq = g_trace_mode_seq + 1u;
    r->run = run;
    r->yaw_ref = ref;
    r->err = err;
    r->err_ramped = ramped;
    r->err_filtered = filtered;
    r->angle_out = angle_out;
    r->gyro_raw = gyro_raw;
    r->gyro_filtered = gyro_filtered;
    r->rate_out = rate_out;
    r->w_smooth = smooth;
    r->x = x;
    r->y = y;
    r->w = w;
    ++s->mode_count;
}

#endif
