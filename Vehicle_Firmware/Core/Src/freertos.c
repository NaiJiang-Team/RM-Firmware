/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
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
#include "rc_rx.h"
#include "tim.h"
#include "usart.h"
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
osMessageQueueId_t RC_Queue;     /* 遥控器帧队列，解析任务往里放，别的任务从里取 */
/* USER CODE END Variables */
/* Definitions for LoRaRxParse */
osThreadId_t LoRaRxParseHandle;
const osThreadAttr_t LoRaRxParse_attributes = {
  .name = "LoRaRxParse",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh3,
};
/* Definitions for ChassisCtrl */
osThreadId_t ChassisCtrlHandle;
const osThreadAttr_t ChassisCtrl_attributes = {
  .name = "ChassisCtrl",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityNormal3,
};
/* Definitions for ArmServoCtrl */
osThreadId_t ArmServoCtrlHandle;
const osThreadAttr_t ArmServoCtrl_attributes = {
  .name = "ArmServoCtrl",
  .stack_size = 192 * 4,
  .priority = (osPriority_t) osPriorityLow3,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartLoRaRxParseTask(void *argument);
void StartChassisCtrlTask(void *argument);
void StartArmServoCtrlTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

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
  RC_Queue = osMessageQueueNew(4U, sizeof(RC_Frame_t), NULL);
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of LoRaRxParse */
  LoRaRxParseHandle = osThreadNew(StartLoRaRxParseTask, NULL, &LoRaRxParse_attributes);

  /* creation of ChassisCtrl */
  ChassisCtrlHandle = osThreadNew(StartChassisCtrlTask, NULL, &ChassisCtrl_attributes);

  /* creation of ArmServoCtrl */
  ArmServoCtrlHandle = osThreadNew(StartArmServoCtrlTask, NULL, &ArmServoCtrl_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartLoRaRxParseTask */
/**
  * @brief  Function implementing the LoRaRxParse thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartLoRaRxParseTask */
void StartLoRaRxParseTask(void *argument)
{
  /* USER CODE BEGIN StartLoRaRxParseTask */
  RC_Frame_t f;

  for(;;)
  {
    /* 把攒着的帧全部取出来，每帧发给队列 */
    while (RC_Poll(&f) != 0U)
    {
      osMessageQueuePut(RC_Queue, &f, 0U, 0U);
    }
    osDelay(2);
  }
  /* USER CODE END StartLoRaRxParseTask */
}

/* USER CODE BEGIN Header_StartChassisCtrlTask */
/**
* @brief Function implementing the ChassisCtrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartChassisCtrlTask */
void StartChassisCtrlTask(void *argument)
{
  /* USER CODE BEGIN StartChassisCtrlTask */
  const uint32_t channels[] = {
    TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_4, TIM_CHANNEL_3
  };
  const unsigned motor_count = sizeof channels / sizeof channels[0];

  for (unsigned i = 0; i < motor_count; ++i) {
    __HAL_TIM_SET_COMPARE(&htim1, channels[i], 0);
    if (HAL_TIM_PWM_Start(&htim1, channels[i]) != HAL_OK) {
      Error_Handler();
    }
  }

  osDelay(500);
  for (;;) {
    for (unsigned i = 0; i < motor_count; ++i) {
      __HAL_TIM_SET_COMPARE(&htim1, channels[i], 2160); // 2160/3600 = 60%
    }
    osDelay(2000);

    for (unsigned i = 0; i < motor_count; ++i) {
      __HAL_TIM_SET_COMPARE(&htim1, channels[i], 0);
    }
    osDelay(2000);
  }
  /* USER CODE END StartChassisCtrlTask */
}

/* USER CODE BEGIN Header_StartArmServoCtrlTask */
/**
* @brief Function implementing the ArmServoCtrl thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartArmServoCtrlTask */
void StartArmServoCtrlTask(void *argument)
{
  /* USER CODE BEGIN StartArmServoCtrlTask */

  for (;;) {
    osDelay(1);
  }
  /* USER CODE END StartArmServoCtrlTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

