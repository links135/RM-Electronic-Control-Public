/* Included by ChassisModeTask.c, alongside the mode-publication handshake. */
typedef struct {
    uint32_t tick, exit_id, mode_epoch, edge_epoch, link_epoch, edge_link_epoch, move_epoch;
    int16_t x, y;
    uint8_t mode, seq, valid, centered_edge;
} HandoverRc;

typedef struct {
    uint32_t wheel_tick[4], gyro_tick, yaw_tick, disturbance;
    int16_t rpm[4];
    float gyro;
    uint8_t valid;
} HandoverFeedback;

volatile uint8_t g_handover_gyro_read_ok;
volatile HandoverLog g_handover_log;
static volatile HandoverRc handover_rc;
typedef struct {
    uint32_t tick, gap_ms, fifo0, pair;
} RcBreakSample;
static volatile RcBreakSample first_rc_break;
volatile struct {
    uint32_t magic, run, cycle, exit_id;
    RcBreakSample sample;
} g_handover_rc_break;
static volatile HandoverFeedback handover_fb;
static volatile uint32_t handover_epoch, handover_ack;
static volatile uint8_t handover_state;
static volatile uint32_t handover_mode_published, handover_move_published;
static volatile HandoverTarget handover_target_published;
static volatile uint32_t handover_rebase_tick;
static volatile uint32_t handover_yaw_observed_tick;
static volatile float handover_yaw_raw, handover_yaw_observed;
static volatile uint8_t handover_yaw_observed_valid;
static uint32_t handover_last_disturbance;
static uint32_t handover_stop_event;
static volatile uint32_t handover_wheel_seq[4];

uint8_t Handover_StopFeedback(float rpm[4], uint32_t seq[4])
{
    uint32_t stamps[4];
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    uint8_t valid = handover_fb.valid;
    for (uint8_t i = 0; i < 4u; ++i) {
        rpm[i] = handover_fb.rpm[i];
        seq[i] = handover_wheel_seq[i];
        stamps[i] = handover_fb.wheel_tick[i];
    }
    __set_PRIMASK(mask);
    uint32_t now = HAL_GetTick();
    for (uint8_t i = 0; i < 4u; ++i) {
        if (now - stamps[i] > HO_WHEEL_AGE_MS) valid &= ~(1u << i);
    }
    return valid & 15u;
}

uint32_t Handover_StopEvent(void)
{
    return handover_stop_event;
}

uint8_t Handover_GetState(void)
{
    return handover_state;
}
static uint32_t handover_seen, handover_started, handover_log_tick;
static uint32_t handover_prev_tick[5];
static uint8_t handover_prev_valid;
static HandoverStill handover_still;

static uint8_t Handover_ReadyYaw(uint32_t now, uint32_t grant, uint32_t tick)
{
    return tick != grant && tick - grant < 0x80000000u &&
           now - tick <= HO_YAW_AGE_MS;
}

static uint8_t Handover_Centered(int16_t x, int16_t y, int32_t threshold)
{
    int32_t dx = (int32_t)x - 1024;
    int32_t dy = (int32_t)y - 1024;
    return dx >= -threshold && dx <= threshold && dy >= -threshold && dy <= threshold;
}

void Handover_Rc(uint8_t mode, uint8_t seq, int16_t ch2, int16_t ch3, uint32_t tick, uint32_t fifo0)
{
    uint8_t previous = handover_rc.mode;
    uint8_t consecutive = handover_rc.valid && (uint8_t)(seq - handover_rc.seq) == 1u &&
                          tick - handover_rc.tick < RC_CAN_TIMEOUT_MS;
    if (handover_rc.valid && seq == handover_rc.seq &&
        tick - handover_rc.tick < RC_CAN_TIMEOUT_MS) return;

    if (!consecutive) {
        if (handover_rc.centered_edge && handover_rc.link_epoch == handover_rc.edge_link_epoch) {
            first_rc_break.tick = tick;
            first_rc_break.gap_ms = tick - handover_rc.tick;
            first_rc_break.fifo0 = fifo0;
            first_rc_break.pair = (uint32_t)handover_rc.seq | ((uint32_t)seq << 8u) |
                ((uint32_t)previous << 16u) | ((uint32_t)mode << 24u);
        }
        ++handover_rc.link_epoch;
    }
    if (previous != mode || !consecutive) ++handover_rc.mode_epoch;
    if (Handover_Centered(handover_rc.x, handover_rc.y, HO_MOVE_COUNTS) !=
        Handover_Centered(ch2, ch3, HO_MOVE_COUNTS)) ++handover_rc.move_epoch;
    if (consecutive && previous == 2u && mode == 3u) {
        handover_rc.centered_edge =
            Handover_Centered(handover_rc.x, handover_rc.y, HO_CENTER_COUNTS) &&
            Handover_Centered(ch2, ch3, HO_CENTER_COUNTS);
        handover_rc.edge_epoch = handover_rc.mode_epoch;
        handover_rc.edge_link_epoch = handover_rc.link_epoch;
        ++handover_rc.exit_id;
    }
    handover_rc.mode = mode;
    handover_rc.seq = seq;
    handover_rc.x = ch2;
    handover_rc.y = ch3;
    handover_rc.tick = tick;
    handover_rc.valid = 1;
}

void Handover_Wheel(uint8_t wheel, int16_t rpm, uint32_t tick)
{
    if (rpm > HO_RPM_EXIT || rpm < -HO_RPM_EXIT ||
        ((handover_fb.valid & (1u << wheel)) &&
         tick - handover_fb.wheel_tick[wheel] > HO_WHEEL_AGE_MS)) ++handover_fb.disturbance;
    handover_fb.rpm[wheel] = rpm;
    handover_fb.wheel_tick[wheel] = tick;
    ++handover_wheel_seq[wheel];
    handover_fb.valid |= (uint8_t)(1u << wheel);
}

void Handover_Yaw(float position, uint32_t tick)
{
    handover_yaw_raw = position;
    handover_fb.yaw_tick = tick;
    handover_fb.valid |= 32u;
}

void Handover_YawObserve(float position, float unwrapped)
{
    /* Caller serializes against the CAN writer and other unwrap callers. */
    if ((handover_fb.valid & 32u) && position == handover_yaw_raw) {
        handover_yaw_observed = unwrapped;
        handover_yaw_observed_tick = handover_fb.yaw_tick;
        handover_yaw_observed_valid = 1;
    } else {
        handover_yaw_observed_valid = 0;
    }
}

void Handover_Gyro(float rate, uint32_t tick)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!(rate >= -HO_GYRO_EXIT && rate <= HO_GYRO_EXIT) ||
        ((handover_fb.valid & 16u) &&
         tick - handover_fb.gyro_tick > HO_GYRO_AGE_MS)) ++handover_fb.disturbance;
    handover_fb.gyro = rate;
    handover_fb.gyro_tick = tick;
    handover_fb.valid |= 16u;
    __set_PRIMASK(mask);
}

static uint16_t Handover_Age(uint32_t now, uint32_t stamp, uint8_t valid)
{
    uint32_t age = now - stamp;
    return valid && age < UINT16_MAX ? (uint16_t)age : UINT16_MAX;
}

static void Handover_Stamp(uint32_t now, const HandoverRc *rc,
                           const HandoverFeedback *fb, const uint16_t ages[6],
                           uint8_t fresh, uint8_t reason, uint8_t entering_block,
                           uint8_t block_detail)
{
#if CHASSIS_TRACE_ENABLE
    if (!trace_active || g_trace.head.state != 2u ||
        g_trace.head.arm_kind != 5u) return;
    if (g_handover_log.run != g_trace.head.run_id) {
        g_handover_log.magic = 0x314f4843u;
        g_handover_log.version = 3u;
        g_handover_log.rows[1].reason = HO_NONE;
        g_handover_rc_break.magic = 0;
        g_handover_log.max_gate_cycles = 0;
        g_handover_log.run = g_trace.head.run_id;
        g_handover_log.count = 0;
    }
    if (g_handover_log.count && !reason && now - handover_log_tick < HO_ROW_MS) return;
    uint32_t count = g_handover_log.count;
    /* Slot 0 preserves entry; slot 1 preserves the first protection transition. */
    uint8_t latch = entering_block && g_handover_log.rows[1].reason == HO_NONE;
    uint32_t slot = latch ? 1u : (count ? 2u + ((count - 1u) % (HO_LOG_N - 2u)) : 0u);
    volatile HandoverRow *row = &g_handover_log.rows[slot];
    row->stamp = DWT->CYCCNT;
    row->cycle = trace_active->cycle;
    row->epoch = handover_epoch;
    for (uint8_t i = 0; i < 4u; ++i) row->rpm[i] = fb->rpm[i];
    for (uint8_t i = 0; i < 6u; ++i) row->age[i] = ages[i];
    row->stick[0] = rc->x;
    row->stick[1] = rc->y;
    row->gyro = fb->gyro;
    row->state = handover_state;
    row->reason = reason;
    row->fresh = fresh;
    /* On the protected row, bits 1..7 describe the selected branch. */
    row->still = handover_still.tracking | (latch ? ((uint32_t)block_detail << 1u) : 0u);
    if (!latch) ++g_handover_log.count;
    handover_log_tick = now;
#endif
}

uint8_t Handover_BeforeAllocation(HandoverTarget *target)
{
    HandoverRc rc;
    RcBreakSample rc_break = {0};
    HandoverFeedback fb;
    uint16_t age[6];
    uint8_t fresh = 0, reason = HO_NONE;
    uint32_t published_mode, published_move, acknowledged;
    uint8_t previous_state = handover_state;
    uint8_t was_active = previous_state != HO_PASS;
    handover_stop_event = 0;
    if (!was_active && handover_rc.exit_id == handover_seen) return 0;

    uint32_t start = DWT->CYCCNT;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    rc = handover_rc;
    if (rc.centered_edge && rc.link_epoch != rc.edge_link_epoch)
        rc_break = first_rc_break;
    fb = handover_fb;
    published_mode = handover_mode_published;
    published_move = handover_move_published;
    acknowledged = handover_ack;
    *target = handover_target_published;
    __set_PRIMASK(mask);
    uint32_t now = HAL_GetTick();
    uint8_t rc_owner = Status.ControlMode == RCMode;
    uint8_t source_ok = rc_owner && !PidTuner_IsActive();
    uint8_t block_detail = 0;
    uint8_t link_ok = rc.valid && now - rc.tick < RC_CAN_TIMEOUT_MS;
    uint8_t edge = rc.exit_id != handover_seen;
    handover_seen = rc.exit_id;
    uint8_t brake = source_ok && link_ok && rc.mode == 3u &&
                    rc.edge_epoch == rc.mode_epoch && rc.centered_edge &&
                    Handover_Centered(rc.x, rc.y, HO_MOVE_COUNTS);

    if (edge && brake) {
        handover_started = now;
        handover_still = (HandoverStill){0};
        handover_prev_valid = 0;
        ++handover_epoch;
        handover_state = HO_BRAKE;
        reason = HO_EDGE;
    } else if (edge && source_ok && link_ok && rc.mode == 3u &&
               rc.edge_epoch == rc.mode_epoch) {
        handover_state = was_active ? HO_WAIT_DRIVE : HO_PASS;
        reason = HO_ENTRY_MOVING;
    }

    uint8_t inside = 1, within = 1, recent = 1;
    for (uint8_t i = 0; i < 4u; ++i) {
        uint8_t bit = (uint8_t)(1u << i);
        age[i] = Handover_Age(now, fb.wheel_tick[i], fb.valid & bit);
        if (age[i] > HO_WHEEL_AGE_MS) recent = 0;
        int32_t rpm = fb.rpm[i];
        if (rpm < 0) rpm = -rpm;
        if (rpm > HO_RPM_ENTER) inside = 0;
        if (rpm > HO_RPM_EXIT) within = 0;
        if (age[i] <= HO_WHEEL_AGE_MS &&
            (!(handover_prev_valid & bit) || fb.wheel_tick[i] != handover_prev_tick[i]))
            fresh |= bit;
        handover_prev_tick[i] = fb.wheel_tick[i];
    }
    age[4] = Handover_Age(now, fb.gyro_tick, fb.valid & 16u);
    age[5] = Handover_Age(now, fb.yaw_tick, fb.valid & 32u);
    if (age[4] <= HO_GYRO_AGE_MS &&
        (!(handover_prev_valid & 16u) || fb.gyro_tick != handover_prev_tick[4])) fresh |= 16u;
    handover_prev_tick[4] = fb.gyro_tick;
    handover_prev_valid = fb.valid;
    float gyro = fb.gyro < 0 ? -fb.gyro : fb.gyro;
    inside &= gyro <= HO_GYRO_ENTER;
    within &= gyro <= HO_GYRO_EXIT;
    recent &= age[4] <= HO_GYRO_AGE_MS && age[5] <= HO_YAW_AGE_MS;

    if (handover_state != HO_PASS) {
        if (link_ok && source_ok && rc.mode != 3u) {
            /* Wait for the mode task to publish the replacement. */
            handover_state = published_mode == rc.mode_epoch ? HO_PASS : HO_WAIT_SPIN;
            reason = HO_MODE;
        } else if (!link_ok || rc.link_epoch != rc.edge_link_epoch) {
            handover_state = HO_BLOCK;
            reason = HO_RC_LOST;
            block_detail = (!rc.valid ? 1u : 0u) |
                           (now - rc.tick >= RC_CAN_TIMEOUT_MS ? 2u : 0u) |
                           (rc.link_epoch != rc.edge_link_epoch ? 4u : 0u);
        } else if (!source_ok) {
            handover_state = HO_BLOCK;
            reason = HO_OWNER;
            block_detail = rc_owner ? 2u : 1u;
        } else if (handover_state == HO_WAIT_SPIN) {
            handover_state = HO_BLOCK;
            reason = HO_MODE;
            block_detail = 1u;
        } else if (handover_state == HO_WAIT_DRIVE) {
            if (published_mode == rc.mode_epoch && published_move == rc.move_epoch) {
                handover_state = HO_PASS;
            } else if (now - handover_started >= HO_DEADLINE_MS) {
                handover_state = HO_BLOCK;
                reason = HO_TIMEOUT;
            }
        } else if (handover_state != HO_BLOCK) {
            if (rc.edge_epoch != rc.mode_epoch) {
                handover_state = HO_BLOCK;
                reason = HO_MODE;
                block_detail = 2u;
            } else if (!Handover_Centered(rc.x, rc.y, HO_MOVE_COUNTS)) {
                handover_state = published_mode == rc.mode_epoch && published_move == rc.move_epoch ?
                                 HO_PASS : HO_WAIT_DRIVE;
                reason = HO_TRANSLATE;
            } else if (!recent || !(gyro >= 0.0f && gyro < 1000.0f)) {
                handover_state = HO_BLOCK;
                reason = HO_FEEDBACK_LOST;
                block_detail = !(gyro >= 0.0f && gyro < 1000.0f);
            } else if (now - handover_started >= HO_DEADLINE_MS) {
                handover_state = HO_BLOCK;
                reason = HO_TIMEOUT;
            } else if (handover_state == HO_REBASE) {
                if (!within || fb.disturbance != handover_last_disturbance) {
                    handover_state = HO_BRAKE;
                    handover_still = (HandoverStill){0};
                    ++handover_epoch;
                } else if (inside && acknowledged == handover_epoch &&
                           published_mode == rc.mode_epoch && published_move == rc.move_epoch) {
                    handover_state = HO_PASS;
                    reason = HO_ACK;
                }
            } else {
                if (fb.disturbance != handover_last_disturbance)
                    handover_still = (HandoverStill){0};
                if (Handover_StillStep(&handover_still, now, inside, within, fresh)) {
                    handover_rebase_tick = now;
                    handover_state = HO_REBASE;
                    reason = HO_STILL;
                }
            }
        }
    }
    handover_last_disturbance = fb.disturbance;
    if (handover_state == HO_BRAKE || handover_state == HO_REBASE || reason == HO_ACK)
        handover_stop_event = rc.exit_id;
    if (!edge && previous_state == handover_state) reason = HO_NONE;
    uint8_t latch_rc = rc.centered_edge && handover_state == HO_BLOCK &&
        reason == HO_RC_LOST && (block_detail & 4u) && trace_active &&
        g_trace.head.state == 2u && g_trace.head.arm_kind == 5u &&
        (g_handover_log.run != g_trace.head.run_id || g_handover_log.rows[1].reason == HO_NONE);
    Handover_Stamp(now, &rc, &fb, age, fresh, reason,
                   (edge || previous_state != HO_BLOCK) && handover_state == HO_BLOCK,
                   block_detail);
    if (latch_rc && g_handover_log.rows[1].reason == HO_RC_LOST) {
        g_handover_rc_break.run = g_handover_log.run;
        g_handover_rc_break.cycle = g_handover_log.rows[1].cycle;
        g_handover_rc_break.exit_id = rc.exit_id;
        g_handover_rc_break.sample = rc_break;
        g_handover_rc_break.magic = 0x31424352u;
    }
    if (trace_active && g_trace.head.state == 2u && g_handover_log.run == g_trace.head.run_id) {
        uint32_t elapsed = DWT->CYCCNT - start;
        if (elapsed > g_handover_log.max_gate_cycles) g_handover_log.max_gate_cycles = elapsed;
    }
    if (handover_state != HO_PASS) return 1;
    if (was_active && published_mode == rc.mode_epoch &&
        published_move == rc.move_epoch) return 2;
    return 0;
}
