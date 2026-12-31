#ifndef __PID_TUNER_TASK_H
#define __PID_TUNER_TASK_H

#include "main.h"
#include <stdint.h>

/*
 * LLM-PID-Tuner firmware link (UART6, DMA RX + DMA TX, text protocol).
 *
 * Telemetry (MCU -> PC), one CSV line per sample at 50 Hz:
 *   timestamp_ms,setpoint,input,output,error,p,i,d
 * Host commands (PC -> MCU, '\n' terminated):
 *   SET P:<kp> I:<ki> D:<kd>   apply gains to all 4 chassis speed loops
 *   SETPOINT:<rpm>             wheel speed setpoint for the selected wheel
 *   TUNE:START,<wheel 0-3>     enter tune mode (RC entry gate required)
 *   TUNE:STOP                  leave tune mode
 *   STATUS                     report tuner state
 * Lines starting with '#' are informational and ignored by the host.
 *
 * UART6 is shared with the referee system; bsp_uart.h selects the role via
 * USE_PID_TUNER (1 = this tuner link, 0 = referee UART).
 *
 * Safety gates:
 *   - entry requires a live RC link, left switch up + right switch down,
 *     and all sticks near center
 *   - while tuning, the right switch must stay down and RC frames must keep
 *     arriving; any violation aborts tune mode and zeroes the wheels
 *   - 15 s without host traffic zeroes the setpoint, 60 s exits tune mode
 */

void    PidTuner_UartInit(void);
void    PidTuner_UartIdleCallback(void);
void    PidTuner_TxCpltCallback(void);
uint8_t PidTuner_Control(float motor_current[4]);
void    PidTuner_TelemetryTick(void);
uint8_t PidTuner_IsActive(void);

#endif
