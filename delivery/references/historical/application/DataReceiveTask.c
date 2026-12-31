#include "DataReceiveTask.h"
#include "DM_can.h"


const motor_measure_t *DJmotor[4];
RC_ctrl_t RC_Ctl, RC_data_ed;
Disconnect Robot_Disconnect;
char RC_Control_Flag = 0;
char MOUSE_Control_Flag = 0;
uint8_t Remote_Receive_Flag = 0;
uint32_t g_rc_last_frame_tick = 0;
PCReceive_t PCDataReceive;
DJI3508MotorReceive_t ChassisMotorReceive[4];

extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef  hdma_usart1_rx;

char PC_ReceiveFlag  = 0;
char PC_ReceiveFlag0 = 0;
char PC_ReceiveFlag1 = 0;

void Get_Motor_Data()
{
	
	
    DJmotor[0] = get_chassis_motor_measure_point(0);
    DJmotor[1] = get_chassis_motor_measure_point(1);
    DJmotor[2] = get_chassis_motor_measure_point(2);
    DJmotor[3] = get_chassis_motor_measure_point(3);   
	
    ChassisMotorReceive[0].Angle = DJmotor[0]->ecd;                //Left Front
    ChassisMotorReceive[0].RealSpeed = DJmotor[0]->speed_rpm;
    ChassisMotorReceive[0].Current = DJmotor[0]->given_current;
    ChassisMotorReceive[1].Angle = DJmotor[1]->ecd;                //Right Front
    ChassisMotorReceive[1].RealSpeed = DJmotor[1]->speed_rpm;
    ChassisMotorReceive[1].Current = DJmotor[1]->given_current;
    ChassisMotorReceive[2].Angle = DJmotor[2]->ecd;                //Left Rear  
    ChassisMotorReceive[2].RealSpeed = DJmotor[2]->speed_rpm;
    ChassisMotorReceive[2].Current = DJmotor[2]->given_current;
    ChassisMotorReceive[3].Angle = DJmotor[3]->ecd;                //Right Rear
    ChassisMotorReceive[3].RealSpeed = DJmotor[3]->speed_rpm;
    ChassisMotorReceive[3].Current = DJmotor[3]->given_current;
    

	
	
	//VOFA_SEND(filtered_speed);

}

void update_RC()
{
}

void PCDataCal(volatile uint8_t rx_buffer[])
{
    if(PC_ReceiveFlag0)
    {
        if((rx_buffer[0]==0x66) && (rx_buffer[1]==0x66))                            // target not recognized
        {
            PCDataReceive.PC_Aiming_Flag=0;
        }
        else if((rx_buffer[0]==0xFF) && (rx_buffer[1]==0x11))                       // target recognized
        {
            PCDataReceive.PC_Aiming_Flag=1;
        }

            }
    else if(PC_ReceiveFlag1)
    {
        
        if((rx_buffer[0]==0x66) && (rx_buffer[1]==0x66))                            // target not recognized
        {
            PCDataReceive.PC_Aiming_Flag=0;
        }
        else if((rx_buffer[0]==0xFF) && (rx_buffer[1]==0x11))                       // target recognized
        {
            PCDataReceive.PC_Aiming_Flag=1;
        }
        
    }
}



