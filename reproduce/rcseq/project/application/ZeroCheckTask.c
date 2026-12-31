#include "ZeroCheckTask.h"
#include "ChassisHandover.h"
#include "DM_can.h"

/* DM4310 yaw position: radians -> degrees */
#define DM4310_RAD_TO_DEG  57.29578f
#include "INS_task.h"
#include "ChassisTask.h"   

Gimbal_t gimbal;

ZeroCheck_t ZeroCheck_Yaw_Motor;
ZeroCheck_t ZeroCheck_Yaw_Gyro;
ZeroCheck_t ZeroCheck_ChassisMotor[4];

Gyro_TypeDef GyroReceive;

extern RobotInit_struct_t Infantry;
extern INS_t INS;
extern DJI3508MotorReceive_t ChassisMotorReceive[4];  

float ChassisMotorTotalAngle[4] = {0};
float ChassisMotorAngleOffset[4] = {0};
static uint8_t chassis_offset_ready = 0;

float INS_ZHENG_MAX=0.0f;
float INS_FU_MIN=0.0f;
/*************************************************************************/
 /*  USE:
 first ：ZeroCheck_Init();    // 过零检测初始化

 then  ：
  ZeroCheck_Cal();     // 执行过零检测计算
  int current_circles = ZeroCheck_Yaw_Motor.Circle;
  Get_Motor_Data();
  VOFA_SEND(current_circles);//发送当前圈数
*/

/***********************************************/


/****************************************************************
 * 函   数  名: ZeroCheck
 * 功 能 说 明: 位置式和速度式过零检测
 * 形      参:
 * 返  回  值:返回转过的总长度
 * *********************************************************** */
float ZeroCheck(ZeroCheck_t *Zero,float Value,short ZeroCheckMode,int ModeFlag)
{
    Zero->ActualValue=Value;
	
	if(1==ModeFlag)
	{
		if(Zero->ActualValue>0)
		{
			if(INS_ZHENG_MAX<Zero->ActualValue)
			{
				INS_ZHENG_MAX=Zero->ActualValue;
			}
		}
		else if(Zero->ActualValue<0)
		{
			if(INS_FU_MIN>Zero->ActualValue)
			{
				INS_FU_MIN=Zero->ActualValue;
			}
		}
	}
	
    Zero->PreError=Zero->ActualValue-Zero->LastValue;
    Zero->LastValue=Zero->ActualValue;

	 if(0==ModeFlag)//电机模式
	 {
		 if(Zero->PreError>0.7f*Zero->CountCycle)//>5734.4 逆时针转动
		{
			Zero->PreError=Zero->PreError-Zero->CountCycle;
			Zero->Circle++;
		}

		if(Zero->PreError<-0.7f*Zero->CountCycle)//<-5734.4 顺时针转动
		{
			Zero->PreError=Zero->PreError+Zero->CountCycle;
			Zero->Circle--;
		}
	 }
	else if(1==ModeFlag)//陀螺仪模式
	{
		 if(Zero->PreError>0.7f*Zero->CountCycle)
		 {
			Zero->PreError=Zero->PreError-Zero->CountCycle;
			Zero->Circle++;
		 }
		 
		 if(Zero->PreError<-0.7f*Zero->CountCycle)
		 {
			Zero->PreError=Zero->PreError+Zero->CountCycle;
			Zero->Circle--;
		 }
	}
    

    if(ZeroCheckMode==Position)
    {
        return Zero->ActualValue-Zero->Circle*Zero->CountCycle;
    }
    else if(ZeroCheckMode==Speeds)
    {
        return Zero->PreError;
    }
    else
    {
        return 0;
    }
}

void ZeroCheck_Cal(void)
{
    gimbal.Yaw.Gyro=ZeroCheck(&ZeroCheck_Yaw_Gyro,INS.Yaw,Position,1);
	//Gimbal.Yaw.Gyro/=57.307;
    gimbal.Yaw.GyroAngularSpeed=INS.Gyro[Z];
	/* Mode and chassis tasks both call this function. Serialize the shared unwrap. */
    uint32_t yaw_mask = __get_PRIMASK();
    __disable_irq();
    float yaw_position = CAN_1.position[0];
    float yaw_unwrapped = ZeroCheck(&ZeroCheck_Yaw_Motor,
                                    yaw_position * DM4310_RAD_TO_DEG, Position, 0);
    gimbal.Yaw.Motor = yaw_unwrapped;
    Handover_YawObserve(yaw_position, yaw_unwrapped);
    __set_PRIMASK(yaw_mask);
    gimbal.Yaw.MotorTransAngle=gimbal.Yaw.Motor-Infantry.Yaw_init;

	//Gimbal.Pitch.Gyro/=57.307;

	
	if (!chassis_offset_ready)
    {
        for (int i = 0; i < 4; i++)
        {
            ChassisMotorAngleOffset[i] = ChassisMotorReceive[i].Angle;
            ZeroCheck_ChassisMotor[i].LastValue = ChassisMotorReceive[i].Angle;
        }
        chassis_offset_ready = 1;
    }

    for (int i = 0; i < 4; i++)
    {
        ChassisMotorTotalAngle[i] = ZeroCheck(&ZeroCheck_ChassisMotor[i],
                                              ChassisMotorReceive[i].Angle,
                                              Position, 0)
                                    - ChassisMotorAngleOffset[i];
    }

}   

/***********************************************************************************
 * 函   数  名: ZeroCheck_Init
 * 功 能 说 明: 过零检测初始化
 * 形      参:
 * 返  回  值:
 * ****************************************************************************** */
void ZeroCheck_Init(void)
{
    ZeroCheck_Yaw_Gyro.Circle=0;
    ZeroCheck_Yaw_Gyro.CountCycle=360;
    ZeroCheck_Yaw_Gyro.LastValue=INS.Yaw;

    ZeroCheck_Yaw_Motor.Circle=0;
    ZeroCheck_Yaw_Motor.CountCycle=360;
    ZeroCheck_Yaw_Motor.LastValue=CAN_1.position[0]*DM4310_RAD_TO_DEG;




	for (int i = 0; i < 4; i++)
    {
        ZeroCheck_ChassisMotor[i].Circle = 0;
        ZeroCheck_ChassisMotor[i].CountCycle = 8192;
        ZeroCheck_ChassisMotor[i].LastValue = ChassisMotorReceive[i].Angle;
    }
}


