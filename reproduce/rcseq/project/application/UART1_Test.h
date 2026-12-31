#ifndef __UART1_TEST_H__
#define __UART1_TEST_H__

#include "stm32f4xx_hal.h"
#include <stdint.h>
#include <stdbool.h>

/* -------- 协议定义 -------- */
#define AUTOAIM_FRAME_HEAD   0xAA
#define AUTOAIM_FRAME_TAIL   0x66
#define AUTOAIM_FRAME_LEN    12u   // AA + 4(yaw) + 4(pitch) + 1(sum) + 55

/* -------- 双缓冲区大小 -------- */
#define DMA_BUF_SIZE         64u   // 每个缓冲区大小，需 >= 最大帧长

/* -------- 解析结果 -------- */
typedef struct {
    float   yaw_error;
    float   pitch_error;
    bool    data_valid;       // 新数据就绪标志
    uint32_t recv_count;      // 成功接收帧计数
    uint32_t err_count;       // 解析失败帧计数
} AutoAimData_t;

/* -------- 对外接口 -------- */
void AutoAim_UART_Init(UART_HandleTypeDef *huart);
void AutoAim_UART_IdleCallback(UART_HandleTypeDef *huart);  // 在 IDLE 中断中调用
bool AutoAim_GetData(float *yaw_err, float *pitch_err);     // 主循环中调用
const AutoAimData_t* AutoAim_GetRawData(void);

/* USB CDC 回显/发送 */
void USB_CDC_EchoHandler(uint8_t *buf, uint32_t len);
uint8_t USB_CDC_Send(uint8_t *buf, uint16_t len);
uint8_t USB_printf(const char *fmt, ...);

#endif /* AUTOAIM_UART_H */

