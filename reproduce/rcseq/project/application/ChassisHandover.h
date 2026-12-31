#ifndef CHASSIS_HANDOVER_H
#define CHASSIS_HANDOVER_H

#include <stdint.h>

/* Candidate values for offline/bench validation, not ground calibration. */
#define HO_CENTER_COUNTS 8
#define HO_MOVE_COUNTS 16
#define HO_RPM_ENTER 60
#define HO_RPM_EXIT 90
#define HO_GYRO_ENTER 0.15f
#define HO_GYRO_EXIT 0.22f
#define HO_WHEEL_AGE_MS 12u
#define HO_GYRO_AGE_MS 15u
#define HO_YAW_AGE_MS 30u
#define HO_SETTLE_MS 100u
#define HO_DEADLINE_MS 1000u
#define HO_ROW_MS 50u
#define HO_LOG_N 16u

enum { HO_PASS, HO_BRAKE, HO_REBASE, HO_BLOCK, HO_WAIT_SPIN, HO_WAIT_DRIVE };
enum {
    HO_NONE, HO_EDGE, HO_STILL, HO_ACK, HO_TRANSLATE, HO_MODE,
    HO_RC_LOST, HO_FEEDBACK_LOST, HO_TIMEOUT, HO_OWNER, HO_ENTRY_MOVING
};

typedef struct {
    uint32_t since;
    uint8_t tracking, seen;
} HandoverStill;

static inline uint8_t Handover_StillStep(HandoverStill *s, uint32_t now,
                                        uint8_t inside, uint8_t within,
                                        uint8_t fresh_mask)
{
    if (!within) {
        s->tracking = s->seen = 0;
        return 0;
    }
    if (!s->tracking && inside) {
        s->tracking = 1;
        s->since = now;
        s->seen = 0;
    }
    if (s->tracking && now != s->since) s->seen |= fresh_mask;
    if (inside && s->tracking && s->seen == 31u && now - s->since >= HO_SETTLE_MS) {
        s->seen = 0;
        return 1;
    }
    return 0;
}

typedef struct {
    uint32_t stamp, cycle, epoch;
    int16_t rpm[4], stick[2];
    float gyro;
    uint16_t age[6]; /* Four motor feedbacks, gyro, yaw. */
    uint8_t state, reason, fresh, still;
} HandoverRow;

typedef struct {
    uint32_t magic, version, run, count, max_gate_cycles;
    HandoverRow rows[HO_LOG_N];
} HandoverLog;

extern volatile HandoverLog g_handover_log;
extern volatile int16_t g_vofa_chassis_applied_w;
uint8_t Handover_GetState(void);
uint32_t Handover_StopEvent(void);
/* Sample actual CAN2 frames once for both wheel PID calls. */
uint8_t Handover_StopFeedback(float rpm[4], uint32_t seq[4]);
extern volatile uint8_t g_handover_gyro_read_ok;
void Handover_Gyro(float rate, uint32_t tick);
void Handover_Yaw(float position, uint32_t tick);
void Handover_YawObserve(float position, float unwrapped);
void Handover_Wheel(uint8_t wheel, int16_t rpm, uint32_t tick);
void Handover_Rc(uint8_t mode, uint8_t seq, int16_t ch2, int16_t ch3, uint32_t tick, uint32_t fifo0);
typedef struct { int16_t x, y, w; } HandoverTarget;
/* Return 0 for the legacy path, 1 for brake, 2 for a complete release target. */
uint8_t Handover_BeforeAllocation(HandoverTarget *target);

#endif
