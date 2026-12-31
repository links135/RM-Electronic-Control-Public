#include "ModeChoose_Task.h"
#include "CAN_receive.h"

extern Status_t Status;
extern RC_ctrl_t RC_Ctl;

extern char RC_Control_Flag ;
extern char MOUSE_Control_Flag ;
uint16_t Lost_Connect = 0;
int Mouse_Delay[2];
int Friction_Flag=0,Surround_Flag=0,Action_Flag=0,SelfProtect_Flag=0,UI_Flag=1;
int Mode_Array=0;
int Last_Friction_Key=0,Last_Surround_Key=0,Last_Action_Key=0,Last_SelfProtect_Key=0;
int Last_KeyMode_Key=0;



void ControlModeChoose(void)
{
    /* RC link now arrives via the CAN1 forward frame (0x300) */
    RC_Control_Flag = ((HAL_GetTick() - g_rc_can_last_tick) < RC_CAN_TIMEOUT_MS) ? 1 : 0;

    if(RC_Control_Flag)
    {
        Status.ControlMode=RCMode;
    }
    else if(MOUSE_Control_Flag)
    {
        Status.ControlMode=MouseKeyMode;
    }
    else
    {
        Status.ControlMode=PowerDownMode;
    }

}
uint16_t i = 0;
void RC_Mode_Choose(RC_ctrl_t RC_Ctl)
{
	
    if(rc_rx_data.s1==1)
    {
		Status.ChassisMode=Chassis_Surround_Mode;//无头模式
    }
    else if(rc_rx_data.s1==3)//正常(地盘跟随)
    {
        Status.ChassisMode=Chassis_Action_Mode;
    }
    else if(rc_rx_data.s1==2)//小陀螺
    {
        Status.ChassisMode=Chassis_SelfProtect_Mode;
    }
    else //自锁
    {
        Status.ChassisMode=Chassis_LockUp_Mode;
    }

}
/******************************
 * 函数名:MouseKey_Mode_Choose
 * 功能说明:键鼠模式选择
 * 形参:Mouse mo ,Key ke
 * 返回值:无
 * ************************** */
void MouseKey_Mode_Choose(RC_ctrl_t RC_Ctl)
{

    /******************************************************** 小陀螺 ctrl (短按 开启/关闭) *************************************************************** */
    /******************************************************** 底盘跟随 Q (开机默认底盘跟随 当底盘模式为其他模式时 按下Q可进入底盘模式) *************************************************************** */
    /******************************************************** 无头模式 E *************************************************************** */
    static uint8_t last_q = 0;
    static uint8_t last_e = 0;
    static uint8_t last_ctrl = 0;

    uint8_t q_press    = (RC_Ctl.key.q    && !last_q);
    uint8_t e_press    = (RC_Ctl.key.e    && !last_e);
    uint8_t ctrl_press = (RC_Ctl.key.ctrl && !last_ctrl);

    /*************** 开机默认：无头 ***************/
    static uint8_t init_flag = 0;
    if(init_flag == 0)
    {
        init_flag = 1;
        Status.ChassisMode = Chassis_Surround_Mode;   // 底盘跟随
    }

    /*************** Ctrl：小陀螺，短按开/关 ***************/
    if(ctrl_press)
    {
        if(Status.ChassisMode == Chassis_SelfProtect_Mode)
        {
            Status.ChassisMode = Chassis_Action_Mode;   // 再按一次关闭，回到底盘跟随
        }
        else
        {
            Status.ChassisMode = Chassis_SelfProtect_Mode; // 开启小陀螺
        }
    }

    /*************** Q：底盘跟随 ***************/
    if(q_press)
    {
        Status.ChassisMode = Chassis_Action_Mode;
    }

    /*************** E：无头模式 ***************/
    if(e_press)
    {
        Status.ChassisMode = Chassis_Surround_Mode; // 你工程里这个看起来就是无头模式
    }

    /*************** 记录上一拍按键值 ***************/
    last_q    = RC_Ctl.key.q;
    last_e    = RC_Ctl.key.e;
    last_ctrl = RC_Ctl.key.ctrl;
}

void PowerDown_Choose()
{
    Status.ChassisMode=Chassis_LockUp_Mode;
}

void Status_Action(void)
{
	
    ControlModeChoose();

    switch(Status.ControlMode)
    {
        case RCMode:
                RC_Mode_Choose(RC_Ctl);
        break;

        case MouseKeyMode:
                MouseKey_Mode_Choose( RC_Ctl);
        break;
		
		case AUTOMode:
                Status.ChassisMode=Chassis_Auto_GOGO;
        break;

        default:
                PowerDown_Choose();
        break;
    }
}
uint16_t mc=0;
void ModeChoose_Task(void const * argument)
{
	vTaskDelay(3);
    while(1)
    {
       mc++;
       if(mc>500)
       {
           mc=0;
       }
        Status_Action();
        osDelay(3);
    }
#if INCLUDE_uxTaskGetStackHighWaterMark
       ModeChoose_high_water=uxTaskGetStackHighWaterMark(NULL);
#endif       
				
     
}

