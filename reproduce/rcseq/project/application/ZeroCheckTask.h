#ifndef __ZERO_CHECK_TASK_H
#define __ZERO_CHECK_TASK_H

#include "main.h"

#define Position 1//计算当前角度(角度范围为-180°~180°,0刻度线左边为负 右边为正)
#define Speeds 2//计算当前速度(依靠编码值的差)

/*过零检测结构体*/
typedef struct 
{
    float Circle; //转过的圈数
    float CountCycle; //转过一圈的总计数周期
    float LastValue; //检测过零量上一次的值
    float ActualValue; //检测过零量当前值
    float PreError; //检测量判断差值
}ZeroCheck_t;

typedef struct
{
    float Gyro;
    float GyroAngularSpeed;
    float Motor;
    float MotorTransAngle;
} GimbalData_t;

typedef struct
{
    GimbalData_t Yaw;
} Gimbal_t;

extern ZeroCheck_t ZeroCheck_ChassisMotor[4];
extern float ChassisMotorTotalAngle[4];
extern float ChassisMotorAngleOffset[4];

float ZeroCheck(ZeroCheck_t *Zero,float Value,short ZeroCheckMode,int ModeFlag);

void ZeroCheck_Cal(void);

/***********************************************************************************
 * 函   数  名: ZeroCheck_Init
 * 功 能 说 明: 过零检测初始化
 * 形      参:
 * 返  回  值:
 * ****************************************************************************** */
void ZeroCheck_Init(void);


#endif