#ifndef CHASSIS_TRACE_H
#define CHASSIS_TRACE_H

#include <stdint.h>
#include "main.h"

#ifndef CHASSIS_TRACE_ENABLE
#define CHASSIS_TRACE_ENABLE 1
#endif

#if CHASSIS_TRACE_ENABLE
#define TRACE_V2 1
#define TRACE_CAP 1200u

typedef struct {
    uint32_t magic, version, header_bytes, record_bytes;
    uint32_t capacity, count, next, state;
    uint32_t run_id, hclk_hz, wheel, trigger_cycle;
    uint32_t trigger_kind, overwritten, dropped, status;
    uint32_t exit_stamp, exit_rx_id, gaps, rejected;
    uint32_t tx_fail, tx_error, tx_esr, tx_tsr;
    uint32_t max_begin, max_end, max_to_tx, max_period;
    uint32_t fb_stamp[4];
    uint32_t rc_max_ms, rc_short, rc_seq_jump, rc_repeat;
    uint32_t rx_errors[2], bad_source[2], irq_max[2];
    uint32_t max_work, work_over, period_long, max_pid_hook;
    uint32_t settle_late, freeze_reason;
    uint32_t mode_count, pending_id, pending_stamp, rx_overflow;
    uint32_t max_hook_sum, stack_words, max_commit, armed_ms;
    uint32_t deadline_skips, rc_frames, arm_kind, pending_count;
    uint32_t trigger_tick, zero_stamp, zero_elapsed, header_crc;
    uint32_t modes[16][3];
    uint32_t age_trigger, age_freeze, age_max, timeout_count;
    uint32_t timeout_ms, trial_flags, mode_change_id, motion_id;
    uint32_t queue_peak, drain_max, stack_max, stack_total;
    uint32_t target_zero, target_restart, last_rc_ms, freeze_ms;
    uint32_t active_cycles, last_mode, arm_delay, overflow_resets;
    uint32_t period_before_freeze, queue_wait_max, exit_wait, first_overflow_ms;
    /* Last 32 bytes are sealed independently at the next task entry. */
    uint32_t freeze_cost, header_cost, final_work, final_period;
    uint32_t final_drain, final_stack, final_commit, timing_crc;
} TraceHeader;

typedef struct {
    uint32_t cycle, t_begin, t_pid, t_req, t_ret, flags;
    float target, rpm, sum1, out1, sum2, out2;
} TraceRow;

typedef struct {
    TraceHeader head;
    TraceRow rows[TRACE_CAP];
    uint16_t row_crc[TRACE_CAP];
    uint32_t seal_cost, seal_work, seal_period, last_timeout_row, last_warning_row, seal_crc;
} TraceImage;

extern volatile TraceImage g_trace;
#define TRACE_SYNC_CTRL_N 128u
#define TRACE_SYNC_MODE_N 48u
#define TRACE_SYNC_POST_N 96u
typedef struct {
    uint32_t stamp, cycle, seq_before, seq_after;
    float x, y, w, q[4];
} TraceSyncCtrl;
typedef struct {
    uint32_t stamp, seq, run;
    float yaw_ref, err, err_ramped, err_filtered, angle_out;
    float gyro_raw, gyro_filtered, rate_out, w_smooth, x, y, w;
} TraceSyncMode;
typedef struct {
    uint32_t magic, version, run, ctrl_count, mode_count, post_count, closed, edge;
    TraceSyncCtrl ctrl[TRACE_SYNC_CTRL_N];
    TraceSyncMode mode[TRACE_SYNC_MODE_N];
} TraceSyncImage;
extern volatile TraceSyncImage g_trace_sync;
extern volatile uint32_t g_trace_mode_seq;
void Trace_SyncControl(uint32_t seq_before, uint32_t seq_after,
                       float x, float y, float w, const float *targets);
void Trace_SyncFollow(float ref, float err, float ramped, float filtered,
                      float angle_out, float gyro_raw, float gyro_filtered,
                      float rate_out, float smooth, float x, float y, float w);
extern volatile uint32_t g_trace_request;
extern volatile uint32_t g_trace_wheel;
extern volatile TraceRow *trace_active;

void Trace_Init(void);
void Trace_Stack(uint32_t words, uint32_t start);
extern volatile uint32_t g_trace_heartbeat, g_trace_uptime;
extern volatile uint32_t trace_enabled, g_trace_rejected;
void Trace_Rc(uint8_t mode, uint32_t centered, uint8_t seq);
void Trace_BadRx(uint32_t bus, uint32_t error);
void Trace_IrqEnd(uint32_t bus, uint32_t start);
void Trace_Begin(void);
void Trace_Targets(const float *targets);
void Trace_End(const float *targets);
void Trace_Feedback(uint32_t wheel);
void Trace_CopyBegin(void);
void Trace_CopyEnd(void);
void Trace_Tuner(void);
void Trace_Before(float target, float rpm);
void Trace_After(float sum, float out);
void Trace_TxResult(uint32_t stamp, uint32_t ok);
#endif
#endif
