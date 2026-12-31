#ifndef TRIGGER_TASK_H
#define TRIGGER_TASK_H

/*
 * Chassis bullet-feed dial (M2006, feedback ID 0x205, command frame 0x1FF)
 *
 * s2 switch (1=up, 3=mid, 2=down):
 *   flick down and release -> single shot (one dial position step)
 *   hold down              -> continuous feed
 *   back to mid            -> stop
 * Stall while feeding -> auto reverse for a short time, then retry.
 */

/* feed dial state machine */
typedef enum
{
  TRG_IDLE = 0,   // idle: motor off or slow constant spin
  TRG_SINGLE,     // single shot: position move of one bullet step
  TRG_CONTINUOUS, // continuous feed while s2 held down
  TRG_REVERSE     // unjam reverse
} TriggerState_t;

/* debug mirror for VOFA (updated every task cycle) */
typedef struct
{
  float position;      // accumulated rotor ecd (continuous)
  float target;        // single-shot target ecd
  float speed_set;     // speed loop setpoint (rpm)
  float speed_actual;  // speed feedback (rpm)
  float pos_err;       // target - position
  float out_current;   // current command actually sent
  float load_state;    // 0=done 1=feeding 2=reversing
} TriggerDebug_t;

extern TriggerState_t g_trigger_state;
extern TriggerDebug_t g_trigger_dbg;

void TriggerTask(void const * argument);

#endif
