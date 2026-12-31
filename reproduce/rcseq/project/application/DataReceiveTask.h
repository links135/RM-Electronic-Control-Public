#ifndef __DATA_RECEIVE_TASK_H
#define __DATA_RECEIVE_TASK_H

#include "main.h"
#include "CAN_receive.h"

typedef struct
{
    //加速度计数据
    float AX;
    float AY;
    float AZ;

    //陀螺仪数据
    float GX;
    float GY;
    float GZ;

    //姿态角
    float PITCH;
    float YAW;
    float ROLL;
}Gyro_TypeDef;

typedef struct
{
    float Yaw_CameraToEnemy_ErrorAngle;
    float Pitch_CameraToEnemy_ErrorAngle;
    uint8_t PC_Aiming_Flag;
}PCReceive_t;


void Get_Motor_Data();
void update_RC();


#endif