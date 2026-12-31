#ifndef MODECHOOSE_TASK_H
#define MODECHOOSE_TASK_H

#include "main.h"

// Select mode for the infantry robot
// Chassis mode selection
#define Chassis_LockUp_Mode         0
#define Chassis_Action_Mode         1
#define Chassis_SelfProtect_Mode    3
#define Chassis_Solo_Mode           4
#define Chassis_Surround_Mode       5
#define Chassis_Auto_GOGO           6




// Remote-control mode selection
#define RCMode                      0
#define MouseKeyMode                1
#define PowerDownMode               2

void ControlModeChoose(void);

void RC_Mode_Choose(RC_ctrl_t RC_Ctl);

void PowerDown_Choose();

void Status_Action(void);

void ModeChoose_Task(void const * argument);



#endif /* MODECHOOSE_TASK_H */
