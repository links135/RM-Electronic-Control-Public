/****************************************************************
 * @文件:Referee_Task.c
 * @说明:RM裁判系统数据处理
 * @版本:V1.0.0
 * @作者:RM
 * @日期:Nov-11-2019
 * *********************************************************** */

/************************* 文件包含 *************************** */
#include "Referee_Task.h"
#include "main.h"
#include "referee.h"
#include "fifo.h"
#include "CRC8_CRC16.h"

/************************* 内部变量 *************************** */
fifo_s_t referee_fifo;
uint32_t Referee_high_water;
unpack_data_t referee_unpack_obj;
uint8_t referee_fifo_buf[REFEREE_FIFO_BUF_LENGTH];

/************************* 外部变量 *************************** */
extern UART_HandleTypeDef huart6;

/************************* 调试变量 *************************** */
int re=0;

void  Referee_Unpack_Fifo_Data(void)
{
  uint8_t byte = 0;
  uint8_t sof = HEADER_SOF;
  unpack_data_t *p_obj = &referee_unpack_obj;

  while ( fifo_s_used(&referee_fifo) )
  {
    byte = fifo_s_get(&referee_fifo);
    switch(p_obj->unpack_step)
    {
      case STEP_HEADER_SOF:
      {
        if(byte == sof)
        {
          p_obj->unpack_step = STEP_LENGTH_LOW;
          p_obj->protocol_packet[p_obj->index++] = byte;
        }
        else
        {
          p_obj->index = 0;
        }
      }break;
      
      case STEP_LENGTH_LOW:
      {
        p_obj->data_len = byte;
        p_obj->protocol_packet[p_obj->index++] = byte;
        p_obj->unpack_step = STEP_LENGTH_HIGH;
      }break;
      
      case STEP_LENGTH_HIGH:
      {
        p_obj->data_len |= (byte << 8);
        p_obj->protocol_packet[p_obj->index++] = byte;

        if(p_obj->data_len < (REF_PROTOCOL_FRAME_MAX_SIZE - REF_HEADER_CRC_CMDID_LEN))
        {
          p_obj->unpack_step = STEP_FRAME_SEQ;
        }
        else
        {
          p_obj->unpack_step = STEP_HEADER_SOF;
          p_obj->index = 0;
        }
      }break;
      case STEP_FRAME_SEQ:
      {
        p_obj->protocol_packet[p_obj->index++] = byte;
        p_obj->unpack_step = STEP_HEADER_CRC8;
      }break;

      case STEP_HEADER_CRC8:
      {
        p_obj->protocol_packet[p_obj->index++] = byte;

        if (p_obj->index == REF_PROTOCOL_HEADER_SIZE)
        {
          if ( verify_CRC8_check_sum(p_obj->protocol_packet, REF_PROTOCOL_HEADER_SIZE) )
          {
            p_obj->unpack_step = STEP_DATA_CRC16;
          }
          else
          {
            p_obj->unpack_step = STEP_HEADER_SOF;
            p_obj->index = 0;
          }
        }
      }break;  
      
      case STEP_DATA_CRC16:
      {
        if (p_obj->index < (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
        {
           p_obj->protocol_packet[p_obj->index++] = byte;  
        }
        if (p_obj->index >= (REF_HEADER_CRC_CMDID_LEN + p_obj->data_len))
        {
          p_obj->unpack_step = STEP_HEADER_SOF;
          p_obj->index = 0;

          if ( verify_CRC16_check_sum(p_obj->protocol_packet, REF_HEADER_CRC_CMDID_LEN + p_obj->data_len) )
          {
            Referee_Data_Solve(p_obj->protocol_packet);
          }
        }
      }break;

      default:
      {
        p_obj->unpack_step = STEP_HEADER_SOF;
        p_obj->index = 0;
      }break;
    }
  }
}

/******************************
 * 函数名:Referee_Task
 * 功能说明:裁判系统任务
 * 形参:无
 * 返回值:无
 * ************************** */
void Referee_Task(void const * argument)
{
    Referee_Struct_Data_Init();
    fifo_s_init(&referee_fifo, referee_fifo_buf, REFEREE_FIFO_BUF_LENGTH);

    while(1)
    {
      re++;
      if(re>500)
      {
        re=0;
      }
		Referee_Unpack_Fifo_Data();	
        
			#if INCLUDE_uxTaskGetStackHighWaterMark
       		 Referee_high_water = uxTaskGetStackHighWaterMark(NULL);//91
		#endif
        osDelay(10);
    }
}
