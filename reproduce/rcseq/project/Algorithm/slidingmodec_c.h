#include "stm32f4xx_hal.h"
#include "math.h"
#ifndef _SMC_C_H_
#define _SMC_C_H_

typedef struct {
	float C;
	float K;
	float target;
	float error_eps;
	float q;
	float p;
	float u_max;
	float J;
	float angle;
	float ang_vel;
	float epsilon;

	float u;

	float error;
	float error_last;
	float target_dot;
	float target_ddot;
	float target_last;

	float s;
	float ds;
} SMC;

void SMC_Init(SMC *smc, float C, float K, float ref, float error_eps,
              float q, float p, float u_max, float J, float epsilon);
void SMC_Tick(SMC *smc, float angle_now, float angle_vel);

float SMC_Sat(float y);
int8_t SMC_Signal(float y);

extern SMC YawSMC;
#endif
