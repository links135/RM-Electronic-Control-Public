#include "main.h"
#include <string.h>
#include "cmsis_os.h"
#include "ins_task.h"
#include "pid_tuner_uart.h"
#include "ChassisTask.h"
#include "ChassisHandover.h"
#include "referee.h"
#include "string.h"
#include "stdio.h"
#include <stdarg.h>
#include "CRC8_CRC16.h"
#include "protocol.h"
#include "usbd_cdc_if.h"
#include "bsp_uart.h"
#include "CAN_receive.h"
#include "TriggerTask.h"
#include "FIR.h"
#include "cap_can.h"

/* 双缓冲区 —— DMA 地址必须为全局/静态，不能在栈上 */
static uint8_t s_dma_buf[2][DMA_BUF_SIZE];
static uint8_t s_active_buf = 0;          // 当前 DMA 正在写的缓冲区索引

static UART_HandleTypeDef *s_huart = NULL;
static AutoAimData_t       s_autoaim_data = {0};

extern char PC_ReceiveFlag;
extern DJI3508MotorReceive_t ChassisMotorReceive[4];
extern Pid_Typedef PIDChassisSpeed[4];
extern Pid_Typedef PIDChassisPosition[4];
extern RC_ctrl_t RC_Ctl;
extern Disconnect Robot_Disconnect;
extern char MOUSE_Control_Flag;
extern const motor_measure_t *DJmotor[9];
extern float ChassisWheelSpeedSet[4] ;
extern float DJI3508MotorCurrent[4] ;
extern float Theta;
extern RobotInit_struct_t Infantry;
extern Gimbal_t gimbal;
extern INS_t INS;
extern float ChassisFollowTargetAngle;
extern Pid_Typedef PIDChassisFollowPosition;
extern USBD_HandleTypeDef hUsbDeviceFS;
extern Pid_Typedef PIDChassisFollowSpeed ;
extern float follow_dbg_w_out;
extern float follow_dbg_w_smooth;
extern Pid_Typedef Chassis_W;
extern PCReceive_t PCDataReceive;
extern FeedForward_t FeedForward_W;
u8 armor_status;
extern game_status_t game_status;
extern game_result_t game_result;
extern game_robot_HP_t game_robot_HP;



/**
 * @brief  从字节流中寻找完整帧并解析
 * @param  buf  缓冲区指针
 * @param  len  有效数据长度
*/


static void parse_frame(const uint8_t *buf, uint16_t len)
{
    if (len < AUTOAIM_FRAME_LEN) return;

    for (uint16_t i = 0; i <= len - AUTOAIM_FRAME_LEN; i++) {
        if (buf[i] != AUTOAIM_FRAME_HEAD) 
        {
            PCDataReceive.PC_Aiming_Flag=0;
            continue;
        }
        if (buf[i + AUTOAIM_FRAME_LEN - 1] != AUTOAIM_FRAME_TAIL)
        { 
             PCDataReceive.PC_Aiming_Flag=0;
             continue;
        }

        // uint8_t sum = 0;
        // for (uint8_t j = 1; j <= 9; j++) sum += buf[i + j];
        // if (sum != buf[i + 10]) 
        // {
        //     PCDataReceive.PC_Aiming_Flag=0;
        //     continue;
        // }
         PCDataReceive.PC_Aiming_Flag=1;

        memcpy(&s_autoaim_data.yaw_error,   &buf[i + 1], sizeof(float));
        memcpy(&s_autoaim_data.pitch_error, &buf[i + 5], sizeof(float));
		armor_status = buf[9];
        s_autoaim_data.data_valid = true;
        s_autoaim_data.recv_count++;

        // 测试用：把 yaw_error 当作底盘移动距离指令
        Chassis_SetDistanceCommand(s_autoaim_data.yaw_error);

        // 不要 return，继续找下一帧，取最新的一帧
        i += AUTOAIM_FRAME_LEN - 1;
    }
}

/**
 * @brief  切换 DMA 到另一个缓冲区（Ping-Pong 切换）
 */
static void switch_dma_buffer(void)
{
    s_active_buf ^= 1;   // 0->1 或 1->0

    /* 停止当前 DMA，重定向到新缓冲区后重启 */
    HAL_UART_DMAStop(s_huart);

    HAL_UART_Receive_DMA(s_huart,
                         s_dma_buf[s_active_buf],
                         DMA_BUF_SIZE);
}


void AutoAim_UART_Init(UART_HandleTypeDef *huart)
{
    s_huart = huart;
    memset(s_dma_buf, 0, sizeof(s_dma_buf));
    s_active_buf = 0;

    /* 启动 DMA 接收到缓冲区 0 */
    //HAL_UART_Receive_DMA(huart, s_dma_buf[s_active_buf], DMA_BUF_SIZE);
	HAL_UART_Receive_DMA(huart, s_dma_buf[s_active_buf], DMA_BUF_SIZE);
	//HAL_UART_Receive_DMA(huart, s_dma_buf[0], AUTOAIM_FRAME_LEN);
    /* 使能串口空闲中断 */
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
}

/**
 * @brief  IDLE 中断回调 —— 在 USARTx_IRQHandler 中调用
 *
 * 用法（在 stm32f4xx_it.c 的 USART1_IRQHandler 中）：
 *   void USART1_IRQHandler(void) {
 *       HAL_UART_IRQHandler(&huart1);
 *       AutoAim_UART_IdleCallback(&huart1);
 *   }
 */
uint16_t lenpc = 0;
void AutoAim_UART_IdleCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;
    if (!__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE)) return;

    /* STM32F4 正确清除 IDLE 标志方式：先读SR再读DR */
    volatile uint32_t tmp;
    tmp = huart->Instance->SR;   // 先读 SR
    tmp = huart->Instance->DR;   // 再读 DR，清除 IDLE
    (void)tmp;                   // 防止编译器优化掉

    uint16_t dma_remaining = __HAL_DMA_GET_COUNTER(huart->hdmarx);
    uint16_t received_len  = DMA_BUF_SIZE - dma_remaining;
	//uart_printf("len=%d\r\n", received_len);
	lenpc = received_len;
    if (received_len == 0) return;

    uint8_t parse_buf_idx = s_active_buf;
    switch_dma_buffer();

    parse_frame(s_dma_buf[parse_buf_idx], received_len);
}
/**
 * @brief  主循环中获取最新自瞄误差数据
 * @return true  有新数据，已写入 yaw_err / pitch_err
 *         false 暂无新数据
 */
bool AutoAim_GetData(float *yaw_err, float *pitch_err)
{
    if (!s_autoaim_data.data_valid) return false;

    *yaw_err   = s_autoaim_data.yaw_error;
    *pitch_err = s_autoaim_data.pitch_error;
    s_autoaim_data.data_valid = false;   // 清除标志，等待下一帧

    return true;
}

/**
    float yaw = 0, pitch = 0;

    if (AutoAim_GetData(&yaw, &pitch))
    {
        char buf[64];
        int len = snprintf(buf, sizeof(buf),
                           "YAW:%.4f  PITCH:%.4f\r\n", yaw, pitch);
        HAL_UART_Transmit(&huart1, (uint8_t*)buf, len, 100);
    }
*/

const AutoAimData_t* AutoAim_GetRawData(void)
{
    return &s_autoaim_data;
}

// HAL_UART_RxCpltCallback 每收满11字节自动触发
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;
    
    parse_frame(s_dma_buf[s_active_buf], AUTOAIM_FRAME_LEN);
    
    // 切换缓冲区继续接收
    s_active_buf ^= 1;
    HAL_UART_Receive_DMA(huart, s_dma_buf[s_active_buf], AUTOAIM_FRAME_LEN);
}
uint16_t t = 0;
float ch_data[CH_COUNT];
/* 每 100 ms 打印一次 CAN1 最新接收帧，防止 USB 日志影响实时控制 */
static void CAN1_USB_Log(void)
{
    static uint32_t last_print_tick;
    const capcan_status_t *cap_status = capcan_get();
    uint32_t std_id;
    uint8_t dlc;
    uint8_t data[8];

    if ((HAL_GetTick() - last_print_tick) < 100U)
    {
        return;
    }
    last_print_tick = HAL_GetTick();

    if (CAN1_GetLatestRxFrame(&std_id, &dlc, data))
    {
        uart_printf("CAN1 RX ID=0x%03lX DLC=%u DATA=%02X %02X %02X %02X %02X %02X %02X %02X\r\n",
                   std_id, dlc, data[0], data[1], data[2], data[3],
                   data[4], data[5], data[6], data[7]);
    }

    /* 打印 0x051 回传帧解析后的超电状态，能量比例转换为百分比 */
    // uart_printf("CAP online=%u output=%u error=0x%02X power=%.2fW limit=%uW energy=%.1f%%\r\n",
    //            capcan_is_online(), cap_status->output_enabled, cap_status->error_code,
    //            cap_status->chassis_power, cap_status->chassis_power_limit,
    //            cap_status->cap_energy * 100.0f);

}

void VOFA_Task(void const * argument) 
{
	 for(;;)  
    {
		static int16_t filtered_speed = 0;
		
       t++;
		const motor_measure_t *trg = get_trigger_motor_measure_point();
		ch_data[0]=(float)trg->speed_rpm;          // trigger motor speed rpm
		ch_data[1]=g_trigger_dbg.speed_set;        // speed loop setpoint
		ch_data[2]=(float)trg->given_current;      // feedback current
		ch_data[3]=g_trigger_dbg.out_current;      // current command
		ch_data[4]=g_trigger_dbg.position;         // accumulated ecd
		ch_data[5]=g_trigger_dbg.target;           // single-shot target
		ch_data[6]=g_trigger_dbg.pos_err;          // position error
		ch_data[7]=(float)g_trigger_state;         // 0=idle 1=single 2=cont 3=reverse
		ch_data[8]=(float)rc_rx_data.s2;           // feed switch: 1=up 3=mid 2=down
		ch_data[9]=(float)trg->ecd;                // raw ecd 0~8191
		ch_data[10]=(float)trg->temperate;         // motor temperature
		{ /* dial angle in degrees, 0~360 (position ecd / 737280 per rev) */
		  float dial_deg = g_trigger_dbg.position / 737280.0f * 360.0f;
		  while (dial_deg >= 360.0f) dial_deg -= 360.0f;
		  while (dial_deg < 0.0f)    dial_deg += 360.0f;
		  ch_data[11]=dial_deg;              // dial current angle deg
		  static float dial_deg_last = 0;
		  float dial_deg_diff = dial_deg - dial_deg_last;   // angle delta per VOFA sample (3ms)
		  if (dial_deg_diff > 180.0f) dial_deg_diff -= 360.0f;   // wrap handling
		  else if (dial_deg_diff < -180.0f) dial_deg_diff += 360.0f;
		  dial_deg_last = dial_deg;
		  ch_data[13]=dial_deg_diff;         // dial angle diff per sample, deg/3ms
		}
		ch_data[12]=g_trigger_dbg.load_state;      // 0=done 1=feeding 2=reversing
        ch_data[14] = (float)rc_rx_data.s1;
        ch_data[15] = ChassisWheelSpeedSet[0];
        ch_data[16] = ChassisMotorReceive[0].RealSpeed;
        ch_data[17] = (float)g_vofa_chassis_applied_w;
        ch_data[18] = (float)Handover_GetState();

		if(t==1)
		{	
            
			JustFloat_SendData_UART6_DMA(ch_data);
          	//JustFloat_SendData_DMA(&huart1, ch_data);
            

        }
		if(t == 1){
            //uart_printf("yaw:%.2f, pitch:%.2f, roll:%.2f\n", INS.Yaw, INS.Pitch, INS.Roll);

		t = 0;
	}


        //CAN1_USB_Log();
        osDelay(3);  // 延时1000ms（1秒）
        //      ↑单位：毫秒（ms）
    }
}

/* USB CDC 命令解析缓冲区 */
static uint8_t s_usb_cmd_buf[64];
static uint8_t s_usb_cmd_len = 0;

static void USB_CDC_ParseCommand(uint8_t *buf, uint32_t len)
{
    for (uint32_t i = 0; i < len; i++)
    {
        uint8_t ch = buf[i];

        if (ch == '\r' || ch == '\n')
        {
            s_usb_cmd_len = 0;
            continue;
        }

        if (s_usb_cmd_len >= sizeof(s_usb_cmd_buf) - 1)
        {
            s_usb_cmd_len = 0;
        }

        s_usb_cmd_buf[s_usb_cmd_len++] = ch;
        s_usb_cmd_buf[s_usb_cmd_len] = '\0';

        if (s_usb_cmd_len >= 4 && strncmp((char *)s_usb_cmd_buf, "POS:", 4) == 0)
        {
            float x, y;
            if (sscanf((char *)s_usb_cmd_buf, "POS:%f,%f", &x, &y) == 2)
            {
                g_usb_pos_x = x;
                g_usb_pos_y = y;
                g_usb_pos_flag = 1;
                s_usb_cmd_len = 0;
            }
        }
        else if (s_usb_cmd_len >= 4 && strncmp((char *)s_usb_cmd_buf, "DIS:", 4) == 0)
        {
            float d;
            if (sscanf((char *)s_usb_cmd_buf, "DIS:%f", &d) == 1)
            {
                g_usb_distance_cmd = d;
                g_usb_distance_cmd_flag = 1;
                s_usb_cmd_len = 0;
            }
        }
    }
}

/* USB CDC 回显：电脑发什么就返回什么，同时解析底盘控制指令 */
void USB_CDC_EchoHandler(uint8_t *buf, uint32_t len)
{
    if (len > 0 && len <= UINT16_MAX)
    {
        CDC_Transmit_FS(buf, (uint16_t)len);
        USB_CDC_ParseCommand(buf, len);
    }
}

/* USB CDC 发送接口 */
uint8_t USB_CDC_Send(uint8_t *buf, uint16_t len)
{
    return CDC_Transmit_FS(buf, len);
}

/* USB printf 式发送接口，使用静态缓冲区，不要在中断里调用 */
#define USB_PRINTF_BUF_SIZE  256u
#define USB_PRINTF_TIMEOUT   10u    // 等待上次发送完成的超时(ms)

uint8_t USB_printf(const char *fmt, ...)
{
    static uint8_t s_printf_buf[USB_PRINTF_BUF_SIZE];
    USBD_CDC_HandleTypeDef *hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceFS.pClassData;
    va_list args;
    int len;
    uint32_t start;

    if (hcdc == NULL) return USBD_FAIL;

    /* 等待上一次发送完成，防止覆写仍在发送中的缓冲区 */
    start = HAL_GetTick();
    while (hcdc->TxState != 0)
    {
        if (HAL_GetTick() - start >= USB_PRINTF_TIMEOUT) return USBD_BUSY;
    }

    va_start(args, fmt);
    len = vsnprintf((char *)s_printf_buf, USB_PRINTF_BUF_SIZE, fmt, args);
    va_end(args);

    if (len <= 0) return USBD_FAIL;
    if (len >= (int)USB_PRINTF_BUF_SIZE) len = USB_PRINTF_BUF_SIZE - 1;

    return USB_CDC_Send(s_printf_buf, (uint16_t)len);
}


