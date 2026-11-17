//
// Created by QQZZ on 2026/11/17.
//


#include "cmsis_os.h"
#include "tim.h"
#include "pid.h"
#include "rc_rx.h"

extern osMessageQueueId_t RC_Queue;


void StartChassisCtrlTask(void *argument)
{
    /* USER CODE BEGIN StartChassisCtrlTask */
    RC_Frame_t frame = {0};
    uint32_t last_frame_ms = 0U;

    const uint32_t channels[] = {
        TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_4, TIM_CHANNEL_3
      };
    const unsigned motor_count = sizeof channels / sizeof channels[0];

    for (unsigned i = 0; i < motor_count; ++i) { // 四路PWM初始化
        __HAL_TIM_SET_COMPARE(&htim1, channels[i], 0);
        if (HAL_TIM_PWM_Start(&htim1, channels[i]) != HAL_OK) {
            Error_Handler();
        }
    }

    osDelay(500);
    for (;;) {
        while (osMessageQueueGet(RC_Queue, &frame, NULL, 0U) == osOK) {
            last_frame_ms = HAL_GetTick();
        }

        uint32_t compare = 0U;
        if (frame.online &&
            (frame.keys & RC_KEY_W) != 0U &&
            HAL_GetTick() - last_frame_ms < RC_TIMEOUT_MS) {
            compare = 2160U;  // 当前 ARR = 3599，对应 60%
            }

        for (unsigned i = 0; i < motor_count; ++i) {
            __HAL_TIM_SET_COMPARE(&htim1, channels[i], compare);
        }
        osDelay(10U);
    }
    /* USER CODE END StartChassisCtrlTask */
}