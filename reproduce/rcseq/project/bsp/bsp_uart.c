/********************************************************************************** 
 * @brief    VOFA+ JustFloat格式发送函数
 * @author   Rain
 * @date     2026-01-27
 * @version  1.0
 * 注意更改CH_COUNT这个宏，需要多少通道自己改，不能8个通道时ch_data[i] i<8;会出现乱码
 * 使用示例：  
// 8通道示例
float ch_data[8] = {1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f};
JustFloat_SendData_DMA(&huart1, ch_data);

// 10通道示例
float ch_data[10];
for(int i = 0; i < 10; i++) {
ch_data[i] = sin(i * 0.1f);
}
JustFloat_SendData_DMA(&huart1, ch_data);

******************************************************************************/
#include "bsp_uart.h"
#include "stm32f4xx_it.h"  
#include "usart.h"
#include "Referee_Task.h"
#include "main.h"
#include "referee.h"
#include "fifo.h"
#include "CRC8_CRC16.h"
#include "ChassisModeTask.h"
#include <string.h>
#include "usart.h"
#include <stdarg.h>
#include <stdio.h>
// 接收数据段
uint8_t UARTBUF[256];
uint16_t len = 0;
volatile uint8_t dma_tx_busy = 0;
// DMA发送缓冲区
static uint8_t tx_buffer[256];
static volatile uint8_t tx_busy = 0;
/* DMA发送忙标志 */
static volatile uint8_t uart6_justfloat_busy = 0;
/* JustFloat发送帧 */
static Frame uart6_justfloat_frame;
static uint8_t *uart6_justfloat_buf = (uint8_t *)&uart6_justfloat_frame;
static uint16_t uart6_justfloat_size = sizeof(Frame);

extern UART_HandleTypeDef huart6;
extern UART_HandleTypeDef huart1;
extern DMA_HandleTypeDef  hdma_usart1_rx;
extern char PC_ReceiveFlag;
extern char PC_ReceiveFlag0;
extern char PC_ReceiveFlag1;


/*****************
裁判系统

*/

/************************* 外部变量 *************************** */
extern fifo_s_t referee_fifo;
extern UART_HandleTypeDef huart6;
extern DMA_HandleTypeDef hdma_usart6_tx;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern uint8_t RefereeSend[128];

/************************* 内部变量 *************************** */
uint8_t usart6_buf[2][512];

float g_usb_distance_cmd = 0.0f;
uint8_t g_usb_distance_cmd_flag = 0;

float g_usb_pos_x = 0.0f;
float g_usb_pos_y = 0.0f;
uint8_t g_usb_pos_flag = 0;

uint8_t pc_rx_buf[2][PC_FRAME_LENGTH];
cmd_vel_t cmd_vel = {0};
camera_data_t camera_data = {0};


uint8_t JustFloat_UART6_IsBusy(void)
{
    return uart6_justfloat_busy;
}

void USART6_Configuration()
{
  SET_BIT(huart6.Instance->CR3, USART_CR3_DMAT);
  SET_BIT(huart6.Instance->CR3, USART_CR3_DMAR);

  __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
  __HAL_UART_ENABLE_IT(&huart6, UART_IT_TC);

  __HAL_DMA_DISABLE(&hdma_usart6_rx);
  while(hdma_usart6_rx.Instance->CR & DMA_SxCR_EN)
  {
    __HAL_DMA_DISABLE(&hdma_usart6_rx);
  }

  __HAL_DMA_DISABLE(&hdma_usart6_tx);
  while(hdma_usart6_tx.Instance->CR & DMA_SxCR_EN)
  {
    __HAL_DMA_DISABLE(&hdma_usart6_tx);
  }

  __HAL_DMA_CLEAR_FLAG(&hdma_usart6_tx, DMA_LISR_TCIF1);
  //__HAL_DMA_CLEAR_FLAG(&hdma_usart6_rx, DMA_LISR_TCIF1);
  __HAL_DMA_CLEAR_FLAG(&hdma_usart6_rx, DMA_HISR_HTIF6);

  hdma_usart6_rx.Instance->PAR = (uint32_t) & (USART6->DR);
  hdma_usart6_rx.Instance->M0AR = (uint32_t)(usart6_buf[0]);
  hdma_usart6_rx.Instance->M1AR = (uint32_t)(usart6_buf[1]);

  hdma_usart6_tx.Instance->PAR = (uint32_t) & (USART6->DR);
  hdma_usart6_tx.Instance->M0AR = (uint32_t)RefereeSend;

  __HAL_DMA_SET_COUNTER(&hdma_usart6_tx, sizeof(RefereeSend));
  __HAL_DMA_SET_COUNTER(&hdma_usart6_rx, USART_RX_BUF_LENGHT);
	
  //SET_BIT(hdma_usart6_tx.Instance->CR, DMA_SxCR_DBM);
  SET_BIT(hdma_usart6_rx.Instance->CR, DMA_SxCR_DBM);
	
  __HAL_DMA_ENABLE(&hdma_usart6_tx);
  __HAL_DMA_ENABLE(&hdma_usart6_rx);
}

/**
 * @brief       UART6初始化函数
 * @param[in]   None
 * @retval      None
 * @note        使能DMA接收和IDLE（空闲中断）
 */
void uart_init(void){
#if USE_PID_TUNER
    PidTuner_UartInit();
#else
        
    __HAL_UART_ENABLE_IT(&huart6, UART_IT_IDLE);
    HAL_UART_Receive_DMA(&huart6, UARTBUF, sizeof(UARTBUF));
#endif
    AutoAim_UART_Init(&huart1);
}

/**
 * @brief       串口格式化输出函数
 * @param[in]   format: 格式化字符串
 * @param[in]   ...: 可变参数列表
 * @retval      None
 * @warning     内部缓冲区256字节，格式化后的字符串不应超过此长度
 * @note        DMA非阻塞式发送
 */
void uart_printf(const char *format, ...)
{
#if !USE_PID_TUNER
    while(tx_busy);

    va_list args;
    va_start(args, format);
    int len = vsnprintf((char *)tx_buffer, sizeof(tx_buffer), format, args);
    va_end(args);

    if (len <= 0)
    {
        return;
    }
    if (len > (int)sizeof(tx_buffer))
    {
        len = sizeof(tx_buffer);
    }

    tx_busy = 1;
    if (HAL_UART_Transmit_DMA(&huart6, tx_buffer, (uint16_t)len) != HAL_OK)
    {
        tx_busy = 0;
    }
#else
    (void)format;
#endif
}



/**
 * @brief UART6 IDLE中断处理函数
 * @param None
 * @retval None
 * @note 在UART6_IRQHandler中调用
 */
void uart_idle_callback(void)
{
    if(__HAL_UART_GET_FLAG(&huart6, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(&huart6);

        /* Stop only RX DMA; HAL_UART_DMAStop would also abort TX DMA. */
        HAL_UART_AbortReceive(&huart6);

        len = sizeof(UARTBUF) - __HAL_DMA_GET_COUNTER(huart6.hdmarx);

        if(len < sizeof(UARTBUF))
        {
            UARTBUF[len] = '\0';
        }
        else
        {
            UARTBUF[sizeof(UARTBUF) - 1] = '\0';
        }

        HAL_UART_Receive_DMA(&huart6, UARTBUF, sizeof(UARTBUF));
    }
}

uint16_t uart6_referee_idle_callback(void)
{
    uint16_t this_time_rx_len = 0;

    if (!__HAL_UART_GET_FLAG(&huart6, UART_FLAG_IDLE))
    {
        return 0;
    }

    __HAL_UART_CLEAR_IDLEFLAG(&huart6);

    if ((huart6.hdmarx->Instance->CR & DMA_SxCR_CT) == RESET)
    {
        __HAL_DMA_DISABLE(huart6.hdmarx);
        this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
        __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
        huart6.hdmarx->Instance->CR |= DMA_SxCR_CT;
        __HAL_DMA_ENABLE(huart6.hdmarx);

        if (this_time_rx_len > 0)
        {
            fifo_s_puts(&referee_fifo, (char *)usart6_buf[0], this_time_rx_len);
        }
    }
    else
    {
        __HAL_DMA_DISABLE(huart6.hdmarx);
        this_time_rx_len = USART_RX_BUF_LENGHT - __HAL_DMA_GET_COUNTER(huart6.hdmarx);
        __HAL_DMA_SET_COUNTER(huart6.hdmarx, USART_RX_BUF_LENGHT);
        huart6.hdmarx->Instance->CR &= ~(DMA_SxCR_CT);
        __HAL_DMA_ENABLE(huart6.hdmarx);

        if (this_time_rx_len > 0)
        {
            fifo_s_puts(&referee_fifo, (char *)usart6_buf[1], this_time_rx_len);
        }
    }

    return this_time_rx_len;
}


/**
* @brief       UART发送完成回调函数
* @param[in]   huart: UART句柄
* @retval      None
* @note        由HAL库自动调用
*/
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if(huart->Instance == USART6)
    {
#if USE_PID_TUNER
        PidTuner_TxCpltCallback();
#else
        uart6_justfloat_busy = 0;
        tx_busy = 0;
#endif
    }
    if(huart->Instance == USART1) {
        dma_tx_busy = 0;
    }
}


/**
 * @brief       串口指令解析函数
 * @param[in]   targStr: 目标指令字符串
 * @param[out]  flag: 匹配成功标志，1:匹配成功，0:未匹配
 * @retval      None
 */
void uart_func(const char* targStr,  uint8_t* flag){

    uint8_t targLen = strlen(targStr);
    if(len >= targLen && !strncmp((char*)UARTBUF, targStr, targLen)){
        *flag = 1;
    }
}

/**
 * @brief       接收数据显示函数（调试用）
 * @param[in]   None
 * @retval      None
 */
void uart_receive_show(void){

    uart_printf("Receive_Show: ");
    for(int i = 0; i < len; i++){
            uart_printf("%c", UARTBUF[i]);
    }
    uart_printf("\r\n");
}

void rec_cmd_vel(cmd_vel_t *cmd){

    if(strncmp((char *)UARTBUF, "CMD:", 4) == 0){
        if(sscanf((char *)UARTBUF, "CMD:%f,%f,%f,%f,%f,%f",&cmd->ax,&cmd->ay,&cmd->az,&cmd->gx,&cmd->gy,&cmd->gz) == 6)
        {
            chassisMode_use_cmd((int32_t)cmd->ax, (int32_t)cmd->ay, (int32_t)cmd->gz);
            uart_printf("收到数据VX:%f, VY:%f, WZ:%f \r\n", cmd->ax, cmd->ay, cmd->gz);
        }
    }
    
}

void rec_cam_data(camera_data_t *cam){

    if(strncmp((char *)UARTBUF, "CAM:", 4) == 0){
        sscanf((char *)UARTBUF, "CAM:%f,%f,%f",
            &cam->Roll,
            &cam->Pitch,
            &cam->Yaw
        );
    }
}
Frame tx_frame;
uint8_t *tx_buffer_ptr = (uint8_t *)&tx_frame;
uint16_t tx_size = sizeof(Frame);  // 自动计算：CH_COUNT*4 + 4

// ========== 发送函数 ==========
HAL_StatusTypeDef JustFloat_SendData_DMA(UART_HandleTypeDef *huart, float *ch_data)
{
    // 不判断busy，直接发
    for(int i = 0; i < CH_COUNT; i++) {
        tx_frame.fdata[i] = ch_data[i];
    }
    tx_frame.tail[0] = 0x00;
    tx_frame.tail[1] = 0x00;
    tx_frame.tail[2] = 0x80;
    tx_frame.tail[3] = 0x7f;

    return HAL_UART_Transmit_DMA(huart, tx_buffer_ptr, tx_size);
}

/**
 * @brief  使用UART6 DMA发送VOFA+ JustFloat数据
 * @param  ch_data: float数组，长度固定为CH_COUNT
 * @retval HAL状态
 */
HAL_StatusTypeDef JustFloat_SendData_UART6_DMA(float *ch_data)
{
    uint8_t i;

    if (ch_data == NULL)
    {
        return HAL_ERROR;
    }

    if (uart6_justfloat_busy)
    {
        return HAL_BUSY;
    }

    for (i = 0; i < CH_COUNT; i++)
    {
        uart6_justfloat_frame.fdata[i] = ch_data[i];
    }

    uart6_justfloat_frame.tail[0] = 0x00;
    uart6_justfloat_frame.tail[1] = 0x00;
    uart6_justfloat_frame.tail[2] = 0x80;
    uart6_justfloat_frame.tail[3] = 0x7F;

    uart6_justfloat_busy = 1;

    if (HAL_UART_Transmit_DMA(&huart6, uart6_justfloat_buf, uart6_justfloat_size) != HAL_OK)
    {
        uart6_justfloat_busy = 0;
        return HAL_ERROR;
    }

    return HAL_OK;
}

/* -------- 中断处理 -------- */
void USART1_IRQHandler(void)
{
	PC_ReceiveFlag = 1;
	
    HAL_UART_IRQHandler(&huart1);
	AutoAim_UART_IdleCallback(&huart1);
	
}
