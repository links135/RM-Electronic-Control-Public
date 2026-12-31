#ifndef __CHASSIS_MODE_TASK_H
#define __CHASSIS_MODE_TASK_H

#include "main.h"


#define Chassis_SelfProtect_Mode    3

#define RCMode                      0
#define MouseKeyMode                1
#define PowerDownMode               2
#define AUTOMode                    3


// Select mode for the infantry robot
typedef struct
{
    short ChassisMode;
    short ControlMode;
}Status_t;

#define pi 3.1416f
float ChassisPositionAngle_Transfrom(float InitPostion);

void Chassis_OmniDirectional_control();

void Chassis_LockUp_Cal();
void Chassis_SelfProtect_Cal(RC_ctrl_t RC_Ctl);
void Chassis_FellowAction_Cal(RC_ctrl_t RC_Ctl);
void Chassis_Surround_Cal(RC_ctrl_t RC_Ctl);

void Chassis_OmniDirectional_Mouse_control(RC_ctrl_t RC_Ctl);

void Chassis_Follow_OmniDirectional_control(float ResetPosition);


void chassisMode_use_cmd(int32_t vx, int32_t vy, int32_t wz);

void ChassisMode_Select(void);

#endif
