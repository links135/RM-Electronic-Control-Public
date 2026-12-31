#include "PCReceive_Task.h"
#include "cmsis_os.h"
#include "DataReceiveTask.h"
extern char PC_ReceiveFlag;
extern char PC_ReceiveFlag0;
extern char PC_ReceiveFlag1;
extern uint8_t pc_rx_buf[2][PC_FRAME_LENGTH];
extern PCReceive_t PCDataReceive;

void PCReceive_Task(void const * argument)
{

	    float yaw = 0, pitch = 0;
	while (1)
	{
		ulTaskNotifyTake(pdTRUE,portMAX_DELAY);

        PC_ReceiveFlag=0;

		if(PC_ReceiveFlag0)
		{
			PCDataCal(pc_rx_buf[0]);
			PC_ReceiveFlag0=0;
		}
		else if(PC_ReceiveFlag1)
		{
			PCDataCal(pc_rx_buf[1]);
			PC_ReceiveFlag1=0;
		}
		if (AutoAim_GetData(&yaw, &pitch))
        {
		
            // 拆成整数+小数，避免 %f
            PCDataReceive.Yaw_CameraToEnemy_ErrorAngle = yaw;
    		PCDataReceive.Pitch_CameraToEnemy_ErrorAngle = pitch;
			
		}
					
		osDelay(3);
	}
}


void PCReceive_Tasktest(void const * argument)
{
		
        PC_ReceiveFlag=0;
		if(PC_ReceiveFlag0)
		{
			PCDataCal(pc_rx_buf[0]);
			PC_ReceiveFlag0=0;
		}
		else if(PC_ReceiveFlag1)
		{
			PCDataCal(pc_rx_buf[1]);
			PC_ReceiveFlag1=0;
		}
	}

