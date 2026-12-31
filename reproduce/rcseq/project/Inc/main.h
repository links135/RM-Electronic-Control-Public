/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.</center></h2>
  *
  * This software component is licensed by ST under Ultimate Liberty license
  * SLA0044, the "License"; You may not use this file except in compliance with
  * the License. You may obtain a copy of the License at:
  *                             www.st.com/SLA0044
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "struct_typedef.h"
#include "CAN_receive.h"
#include "remote_control.h"
#include "CAN_receive.h"
#include "ChassisModeTask.h"
#include "PID.h"
#include "PIDInit.h"
#include "remote_control.h"
#include "ChassisTask.h"
#include "stdio.h"
#include "string.h"
#include <stdarg.h>
#include "bsp_can.h"
#include "ZeroCheckTask.h"
#include "ModeChoose_Task.h"
#include "FIR.h"
#include "DataReceiveTask.h"
#include "bsp_uart.h"
#include "PCReceive_Task.h"
#include "UART1_Test.h"
#include "congfig.h"
#include "stdint.h"
#include "ins_task.h"

#define ARM_MATH_CM4

#include "arm_math.h"
#include "math.h"

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

typedef uint8_t u8;
typedef uint16_t u16;
typedef uint32_t u32;
typedef int8_t i8;
typedef int16_t i16;
typedef int32_t i32;
typedef float f32;
typedef double f64;

typedef struct
{
    int8_t Gyro_Direction;//陀螺仪方向(取正面朝上还是反面朝上)
    int8_t PitchMotor_Direction;//Pitch轴电机的朝向(电机是左边还是右边)
    unsigned short Pitch_init;//Pitch初始化数据
    float Yaw_init;//yaw轴初始化数据
    unsigned short Solo_yaw_init;//单挑模式yaw轴初始化数据
    unsigned short Low_frictionSpeed;//低速摩擦轮数据
    unsigned short Medium_frictionSpeed;//中速摩擦轮数据
    unsigned short High_frictionSpeed;//高速摩擦轮数据
    short Pitch_max_angle;//存储Pitch轴电机的最大俯仰角
    short Pitch_min_angle;//存储Pitch轴电机的最小俯仰角

}RobotInit_struct_t;
/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
#define RSTN_IST8310_Pin GPIO_PIN_6
#define RSTN_IST8310_GPIO_Port GPIOG
#define LED_R_Pin GPIO_PIN_12
#define LED_R_GPIO_Port GPIOH
#define DRDY_IST8310_Pin GPIO_PIN_3
#define DRDY_IST8310_GPIO_Port GPIOG
#define DRDY_IST8310_EXTI_IRQn EXTI3_IRQn
#define LED_G_Pin GPIO_PIN_11
#define LED_G_GPIO_Port GPIOH
#define LED_B_Pin GPIO_PIN_10
#define LED_B_GPIO_Port GPIOH
#define CS1_ACCEL_Pin GPIO_PIN_4
#define CS1_ACCEL_GPIO_Port GPIOA
#define INT1_ACCEL_Pin GPIO_PIN_4
#define INT1_ACCEL_GPIO_Port GPIOC
#define INT1_ACCEL_EXTI_IRQn EXTI4_IRQn
#define INT1_GYRO_Pin GPIO_PIN_5
#define INT1_GYRO_GPIO_Port GPIOC
#define INT1_GYRO_EXTI_IRQn EXTI9_5_IRQn
#define CS1_GYRO_Pin GPIO_PIN_0
#define CS1_GYRO_GPIO_Port GPIOB
/* USER CODE BEGIN Private defines */

extern UART_HandleTypeDef huart1;

/**
 * @brief VOFA+ JustFloat 格式发送宏
 * @param ... 填入你想看的变量（最多支持 10 个左右，需为 float 或能转为 float）
 */
#define UART1_SEND(...) do { \
    float _vofa_data[] = {__VA_ARGS__}; \
    HAL_UART_Transmit(&huart1, (uint8_t *)_vofa_data, sizeof(_vofa_data), 10); \
} while(0)

#define ABS(x) ((x)>0? (x):(-(x))) 
#define LIMIT_MAX_MIN(x, max, min)	(((x) <= (min)) ? (min):(((x) >= (max)) ? (max) : (x)))




// void uart_printf(const char *format, ...);
void update_RC();
/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
