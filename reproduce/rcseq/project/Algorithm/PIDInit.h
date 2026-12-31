#ifndef PIDINIT_H
#define PIDINIT_H

#include <main.h>


void Pid_all_Init();

void PIDChassisPosition_Init();	
void PIDChassisSpeed_Init();
void PIDChassisFollowSpeed_Init();
void PIDChassisFollowPosition_Init();
void Chassis_Selfspeed_PID(void);

#endif
