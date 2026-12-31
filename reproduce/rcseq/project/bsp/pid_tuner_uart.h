#ifndef __PID_TUNER_UART_H
#define __PID_TUNER_UART_H

#include "stm32f4xx_hal.h"
#include <stdint.h>

void pid_tuner_uart_init(void);
void pid_tuner_idle_callback(void);
void pid_tuner_send_wave(float *ch_data);
void pid_tuner_tx_complete_callback(void);

#endif
