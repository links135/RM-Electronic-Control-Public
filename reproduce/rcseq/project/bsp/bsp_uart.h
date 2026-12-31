#ifndef __BSP_UART_H
#define __BSP_UART_H

#include "main.h" 
#include "struct_typedef.h"
#include "PidTunerTask.h"
#include "stdio.h"
#include "string.h"
#include <stdarg.h>

// ========== 配置区域 ==========
#define USE_PID_TUNER 0  // 1: UART6 as llm-pid-tuner link, 0: referee UART
#define CH_COUNT 19  // 14 trigger channels and 5 chassis channels
#define PC_RX_BUF_NUM   16u
#define PC_FRAME_LENGTH 8u
#define USART_RX_BUF_LENGHT     512
// ========== 数据结构 ==========
typedef struct {
    float fdata[CH_COUNT];           // 浮点数据数组
    unsigned char tail[4];           // 帧尾 {0x00, 0x00, 0x80, 0x7f}
} Frame;


extern uint8_t UARTBUF[256];
extern uint16_t len;

typedef struct {
    float  ax;
    float  ay;       
    float  az; 
    float  gx;
    float  gy;
    float  gz;        
}cmd_vel_t;

typedef struct {
    float  Roll;
    float  Pitch;       
    float  Yaw;      
}camera_data_t;

void uart_printf(const char *format, ...);
void uart_init(void);
void uart_idle_callback(void);
uint16_t uart6_referee_idle_callback(void);
void uart_receive_show(void);
void uart_func(const char* targStr,  uint8_t* flag);
void rec_cmd_vel(cmd_vel_t *cmd);
void rec_cam_data(camera_data_t *cam);
void uart6_idle_user_hook(uint16_t rx_len);
void USART6_Configuration();


HAL_StatusTypeDef JustFloat_SendData_UART6_DMA(float *ch_data);
uint8_t JustFloat_UART6_IsBusy(void);

extern cmd_vel_t cmd_vel;
extern camera_data_t camera_data;

// UART6 距离指令（测试用）
extern float g_usb_distance_cmd;
extern uint8_t g_usb_distance_cmd_flag;

// UART6 二维位移指令（测试用）
extern float g_usb_pos_x;
extern float g_usb_pos_y;
extern uint8_t g_usb_pos_flag;

#endif
