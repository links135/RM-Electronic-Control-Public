/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "bsp_uart.h"
#include "PCReceive_Task.h"
#include "ModeChoose_Task.h"
#include "ChassisModeTask.h"
#include "ChassisTask.h"
#include "INS_task.h"
#include "Referee_Task.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */
osThreadId testHandle;
osThreadId test1Handle;
osThreadId test2Handle;
osThreadId test3Handle;
osThreadId modechoose_taskHandle;
osThreadId chassisMode_taskHandle;
osThreadId chassis_taskHandle;
osThreadId pcreceive_taskHandle;
osThreadId vofa_taskHandle;
osThreadId ins_taskHandle;
osThreadId dmmotor_taskHandle;
osThreadId referee_taskHandle;
osThreadId trigger_taskHandle; /* 裁判系统任务句柄 */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void test_task(void const * argument);
void ModeChoose_Task(void const * argument);
void ChassisMode_Task(void const * argument);
void Chassis_Task(void const * argument);
void PCReceive_Task(void const * argument);
void VOFA_Task(void const * argument);
void INS_Task(void const * argument);
void DM_Motor_Task(void const * argument);
void TriggerTask(void const * argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* GetIdleTaskMemory prototype (linked to static allocation support) */
void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize );

/* GetTimerTaskMemory prototype (linked to static allocation support) */
void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize );

/* USER CODE BEGIN GET_IDLE_TASK_MEMORY */
static StaticTask_t xIdleTaskTCBBuffer;
static StackType_t xIdleStack[configMINIMAL_STACK_SIZE];

void vApplicationGetIdleTaskMemory( StaticTask_t **ppxIdleTaskTCBBuffer, StackType_t **ppxIdleTaskStackBuffer, uint32_t *pulIdleTaskStackSize )
{
  *ppxIdleTaskTCBBuffer = &xIdleTaskTCBBuffer;
  *ppxIdleTaskStackBuffer = &xIdleStack[0];
  *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
  /* place for user code */
}
/* USER CODE END GET_IDLE_TASK_MEMORY */

/* USER CODE BEGIN GET_TIMER_TASK_MEMORY */
static StaticTask_t xTimerTaskTCBBuffer;
static StackType_t xTimerStack[configTIMER_TASK_STACK_DEPTH];

void vApplicationGetTimerTaskMemory( StaticTask_t **ppxTimerTaskTCBBuffer, StackType_t **ppxTimerTaskStackBuffer, uint32_t *pulTimerTaskStackSize )
{
  *ppxTimerTaskTCBBuffer = &xTimerTaskTCBBuffer;
  *ppxTimerTaskStackBuffer = &xTimerStack[0];
  *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
  /* place for user code */
}
/* USER CODE END GET_TIMER_TASK_MEMORY */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of test */
  // osThreadDef(test, test_task, osPriorityNormal, 0, 128);
  // testHandle = osThreadCreate(osThread(test), NULL);




  /* USER CODE BEGIN RTOS_THREADS */

  osThreadDef(ModeChoose, ModeChoose_Task, osPriorityNormal, 0, 256);
  modechoose_taskHandle = osThreadCreate(osThread(ModeChoose), NULL);

  osThreadDef(ChassisMode, ChassisMode_Task, osPriorityNormal, 0, 512);
  chassisMode_taskHandle = osThreadCreate(osThread(ChassisMode), NULL);

  osThreadDef(Chassis, Chassis_Task, osPriorityNormal, 0, 256);
  chassis_taskHandle = osThreadCreate(osThread(Chassis), NULL);

#if !USE_PID_TUNER
  /* UART6 用作裁判系统时，创建数据解析任务为超电提供功率参数 */
  osThreadDef(Referee, Referee_Task, osPriorityNormal, 0, 256);
  referee_taskHandle = osThreadCreate(osThread(Referee), NULL);
#endif

  osThreadDef(PCReceive, PCReceive_Task, osPriorityNormal, 0, 256);
  pcreceive_taskHandle = osThreadCreate(osThread(PCReceive), NULL);


  osThreadDef(vofatask, VOFA_Task, osPriorityNormal, 0, 512);
  vofa_taskHandle = osThreadCreate(osThread(vofatask), NULL);


  osThreadDef(instask, INS_Task, osPriorityNormal, 0, 256);
  ins_taskHandle = osThreadCreate(osThread(instask), NULL);

  osThreadDef(Trigger, TriggerTask, osPriorityNormal, 0, 256);
  trigger_taskHandle = osThreadCreate(osThread(Trigger), NULL);

  // osThreadDef(dmtask, DM_Motor_Task, osPriorityNormal, 0, 256);
  // dmmotor_taskHandle = osThreadCreate(osThread(dmtask), NULL);

  /* USER CODE END RTOS_THREADS */

}

/* USER CODE BEGIN Header_test_task */
/**
  * @brief  Function implementing the test thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_test_task */
__weak void test_task(void const * argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();

  /* USER CODE BEGIN test_task */
  /* Infinite loop */
  for(;;)
  {
  }
  /* USER CODE END test_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
