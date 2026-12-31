#include "PIDInit.h"

Pid_Typedef PIDChassisSpeed[4];
Pid_Typedef PIDChassisPosition[4];
Pid_Typedef PIDChassisFollowPosition;
Pid_Typedef PIDChassisFollowSpeed ;
Pid_Typedef Chassis_W;


FeedForward_t FeedForward_W;

#if Robot_ID == 3 // 步兵全向轮
void Chassis_Selfspeed_PID(void)
{
	PID_Init(&Chassis_W,8.0,0.5,0.1,15600,0,10);//17200//24000
}

void PIDChassisFollowSpeed_Init(void)
{
	PID_Init(&PIDChassisFollowSpeed ,8.0,0.5,0.1,6000,0,10);
}


void PIDChassisFollowPosition_Init(void)
{
	PID_Init(&PIDChassisFollowPosition	,15.0,0,0.5,1600,0,1);
}

/* 底盘位置环初始化 */
void PIDChassisPosition_Init(void)
{
	PID_Init(&PIDChassisPosition[0],0.5, 0.0, 0.0,2000, 500, 1);
	PID_Init(&PIDChassisPosition[1],0.5, 0.0, 0.0,2000, 500, 1);
	PID_Init(&PIDChassisPosition[2],0.5, 0.0, 0.0,2200, 500, 1);
	PID_Init(&PIDChassisPosition[3],0.5, 0.0, 0.0,2200, 500, 1);
}	
/* 底盘速度环初始化 */
void PIDChassisSpeed_Init(void)
{
	PID_Init(&PIDChassisSpeed[0],10.0, 0.4, 0.0,10000, 2000, 10);//
	PID_Init(&PIDChassisSpeed[1],11.2, 0.4, 0.0,10000, 2000, 10);
	PID_Init(&PIDChassisSpeed[2],12, 0.6, 0.0,10000, 2000, 10);
	PID_Init(&PIDChassisSpeed[3],11, 0.5, 0.0,10000, 2000, 10);
}


/* 全部PID初始化 */
void Pid_all_Init(void)
{
    PIDChassisPosition_Init();
    PIDChassisSpeed_Init();
	PIDChassisFollowSpeed_Init();
	PIDChassisFollowPosition_Init();
	Chassis_Selfspeed_PID();
}

#elif Robot_ID == 7 // 轮腿void Chassis_Selfspeed_PID(void)
{
	PID_Init(&Chassis_W,1.0,1,0.1,2000,0,10);
}

//void PID_Init(Pid_Typedef *pid, float p, float i, float d, float out_max, float i_max, float dead_zone)
void PIDChassisFollowSpeed_Init(void)
{
	PID_Init(&PIDChassisFollowSpeed ,1.0,0,0.5,100,0,10);
}


void PIDChassisFollowPosition_Init(void)
{
	PID_Init(&PIDChassisFollowPosition	,1.0,0,0.5,2000,0,10);
}

/* 底盘位置环初始化 */
void PIDChassisPosition_Init(void)
{
	PID_Init(&PIDChassisPosition[0],2, 1.0, 0.1,8000, 1100, 10);
	PID_Init(&PIDChassisPosition[1],2, 1.0, 0.1,8000, 1100, 10);
	PID_Init(&PIDChassisPosition[2],2, 1.0, 0.1,8000, 1100, 10);
	PID_Init(&PIDChassisPosition[3],2, 1.0, 0.1,8000, 1100, 10);
}	
/* 底盘速度环初始化 */
void PIDChassisSpeed_Init(void)
{
	PID_Init(&PIDChassisSpeed[0],1.45, 2.0, 0.2,6000, 2000, 10);
	PID_Init(&PIDChassisSpeed[1],1.45, 2.0, 0.2,6000, 2000, 10);
	PID_Init(&PIDChassisSpeed[2],1.45, 2.0, 0.2,6000, 2000, 10);
	PID_Init(&PIDChassisSpeed[3],1.45, 2.0, 0.2,6000, 2000, 10);
}


/* 全部PID初始化 */
void Pid_all_Init(void)
{
    PIDChassisPosition_Init();
    PIDChassisSpeed_Init();
	PIDChassisFollowSpeed_Init();
	PIDChassisFollowPosition_Init();
	Chassis_Selfspeed_PID();
}


#endif