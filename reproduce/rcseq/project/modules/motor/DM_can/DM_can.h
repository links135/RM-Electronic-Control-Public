#ifndef __DM_CAN_H__
#define __DM_CAN_H__

#include "main.h"
#include "can.h"
#include "bsp_can.h"


#define Motar_mode 0	//设置模式为何种模式，为0为IMT模式，为1为位置速度模式，为2为速度模式

#define P_MIN_4310 -3.14159		//位置最小值
#define P_MAX_4310 3.14159		//位置最大值
#define V_MIN_4310 -30			//速度最小值
#define V_MAX_4310 30			//速度最大值
#define KP_MIN_4310 0.0		//Kp最小值
#define KP_MAX_4310 500.0	//Kp最大值
#define KD_MIN_4310 0.0		//Kd最小值
#define KD_MAX_4310 5.0		//Kd最大值
#define T_MIN_4310 -10			//转矩最小值
#define T_MAX_4310 10			//转矩最大值

typedef struct
{
	int p_int[3],v_int[3],t_int[3];						//这里可根据电机数目自行修改，读取三个电机的位置、速度、转矩
	float position[3],velocity[3],torque[3];	//三个电机的位置、速度、转矩解析存储
	uint8_t  Tx_Data[8];												//数据发送存储
	uint8_t  RxData[8];												//数据接收存储
	CAN_RxHeaderTypeDef Rx_pHeader;
}CANx_t;
extern CANx_t CAN_1,CAN_2;


float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x, float x_min, float x_max, int bits);

void MIT_CtrlMotor(CAN_HandleTypeDef* hcan,uint16_t id, float _pos, float _vel,
float _KP, float _KD, float _torq);
void PosSpeed_CtrlMotor(CAN_HandleTypeDef* hcan, uint16_t id, float _pos, float _vel);
void Speed_CtrlMotor(CAN_HandleTypeDef* hcan, uint16_t ID, float _vel);
uint8_t CANx_SendStdData(CAN_HandleTypeDef *hcan, uint16_t id, uint8_t *data, uint8_t len);

void Motor_enable(void);
void Motor_control(void);
void DM_Motor_Task(void const * argument);

#endif /* __DM_CAN_H__ */
