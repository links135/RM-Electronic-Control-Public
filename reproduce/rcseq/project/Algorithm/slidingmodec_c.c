#include "slidingmodec_c.h"
#include <math.h>

SMC YawSMC;

void SMC_Init(SMC *smc, float C, float K, float ref, float error_eps,
              float q, float p, float u_max, float J, float epsilon)
{
	smc->C = C;
	smc->K = K;
	smc->target = ref;
	smc->error_eps = error_eps;
	smc->q = q;
	smc->p = p;
	smc->u_max = u_max;
	smc->J = J;
	smc->epsilon = epsilon;

	smc->angle = 0;
	smc->ang_vel = 0;
	smc->u = 0;
	smc->error = 0;
	smc->error_last = 0;
	smc->target_dot = 0;
	smc->target_ddot = 0;
	smc->target_last = 0;
	smc->s = 0;
	smc->ds = 0;
}

float SMC_Sat(float y)
{
	if (fabsf(y) <= 1)
		return y;
	else
		return SMC_Signal(y);
}

int8_t SMC_Signal(float y)
{
	if (y > 0)
		return 1;
	else if (y == 0)
		return 0;
	else
		return -1;
}

void SMC_Tick(SMC *smc, float angle_now, float angle_vel)
{
	smc->angle = angle_now;
	smc->ang_vel = angle_vel;
	float e_qp;
	float qp = smc->q / smc->p;

	smc->error = smc->angle - smc->target;
	float error_dot = smc->ang_vel - smc->target_dot;
	smc->target_ddot = (smc->target - smc->target_last) - smc->target_dot;
	smc->target_dot = (smc->target - smc->target_last);

	if (fabsf(smc->error) < smc->error_eps)
	{
		smc->target_last = smc->target;
		smc->u = 0;
		return;
	}

	if (smc->error < 0)
		e_qp = -powf(fabsf(smc->error), qp);
	else
		e_qp = powf(fabsf(smc->error), qp);

	smc->s = error_dot + smc->C * e_qp;
	smc->ds = -smc->epsilon * SMC_Sat(smc->s) - smc->K * smc->s;
	smc->u = smc->J * (smc->target_ddot + smc->ds - smc->C * qp * error_dot * e_qp / (smc->error));

	if (fabsf(smc->error) < 1)
	{
		smc->error = smc->angle - smc->target;

		smc->s = smc->C * smc->error + error_dot;//smc surface
		smc->u = smc->J * (smc->target_ddot - smc->C * error_dot - smc->epsilon * SMC_Sat(smc->s) - smc->K * smc->s);
	}

	if (smc->u > smc->u_max)
		smc->u = smc->u_max;
	if (smc->u < -smc->u_max)
		smc->u = -smc->u_max;

	smc->target_last = smc->target;
}
