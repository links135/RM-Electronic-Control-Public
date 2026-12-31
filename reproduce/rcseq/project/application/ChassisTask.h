#ifndef __CHASSIS_TASK_H
#define __CHASSIS_TASK_H

#include "main.h"


// Convert M3508 motor RPM to chassis velocity
#define M3508_MOTOR_RPM_TO_VECTOR 0.000545f // 0.000545f = (1/60) * (1/15.7647) * (3.14159265359 * 0.164), rpm -> m/s
#define CHASSIS_TASK_INIT_TIME 400
#define CHASSIS_VX_RC_SEN 0.006f
#define CHASSIS_VY_RC_SEN 0.005f
#define CHASSIS_WZ_RC_SEN 0.01f
#define CHASSIS_MOTOR_RPM_TO_VECTOR_SEN 0.000545f

// Decompose chassis velocity into four wheel speeds
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VX 0.25f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_VY 0.25f
#define MOTOR_SPEED_TO_CHASSIS_SPEED_WZ 0.25f
#define MOTOR_DISTANCE_TO_CENTER 0.20f

// Distance control macros for chassis wheels
#define WHEEL_DIAMETER_M       0.164f   // 轮径，单位 m，按实际轮子修改
#define M3508_GEAR_RATIO       15.7647f    // M3508 减速箱减速比
#define ENCODER_COUNTS_PER_REV 8192.0f  // 编码器 0~8191
#define METERS_TO_ENCODER_COUNTS(m) \
    ((m) / (3.14159265359f * WHEEL_DIAMETER_M) * M3508_GEAR_RATIO * ENCODER_COUNTS_PER_REV)

typedef struct
{
    uint16_t Angle;      // mechanical angle
    int16_t RealSpeed;   // motor speed
    int16_t Current;     // actual motor current
    uint8_t Temperature; // motor temperature
} DJI3508MotorReceive_t;

/* chassis speed structure */
typedef struct
{
    short ChassisSpeedX;
    short ChassisSpeedY;
    short ChassisSpeedW;

    short ChassisSpeedset_X; // target speed
    short ChassisSpeedset_Y;
    short ChassisSpeedset_W;
} ChassisSpeed_t;

extern float ChassisWheelPositionSet[4];

void chassis_test1();
void chassis_test2();
void Chassis_CurrentPid_Cal();
void Chassis_Action_Cal();
void Chassis_Task(void const *argument);
void chassis_xyw();
void Chassis_Cal();
void Chassis_SetMoveDistanceMeters(float distance_m);
void Chassis_SetMovePositionXY(float x_m, float y_m);
void Chassis_SetDistanceCommand(float distance);
void Chassis_DistanceCommand_Update(void);

#endif
