//
// Created by QQZZ on 2026/11/17.
//


#include <stdlib.h>

#include "cmsis_os.h"
#include "tim.h"
#include "pid.h"
#include "rc_rx.h"
#include "chassis_mecanum.h"

extern osMessageQueueId_t RC_Queue;

static void chassis_mix(int16_t forward,int16_t right,
    float target_rpm[4]) {
    if (abs(forward) >= abs(right)) {
        right = 0;
    }else {
        forward = 0;
    }
    float right_mps = right / 1000.0f * 0.5f;
    float forward_mps = forward / 1000.0f* 0.5f;
    Mecanum_Calculate(right_mps,forward_mps,0.0f,target_rpm);
}

void StartChassisCtrlTask(void *argument) {
    /* USER CODE BEGIN StartChassisCtrlTask */
    RC_Frame_t frame = {0};
    uint32_t last_frame_ms = 0U;

    const uint32_t channels[] = {
        TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_4, TIM_CHANNEL_3
      };
    const unsigned motor_count = sizeof channels / sizeof channels[0];

    GPIO_TypeDef *const dir_ports[] = {GPIOA, GPIOB, GPIOB, GPIOA};
    const uint16_t dir_pins[] = {
        GPIO_PIN_3, GPIO_PIN_1,
        GPIO_PIN_9, GPIO_PIN_12
    };
    const float full_stick_rpm = 0.5f * 60.0f /
        (2.0f * PI * WHEEL_RADIUS);

    for (unsigned i = 0; i < motor_count; ++i) { // 四路PWM初始化
        __HAL_TIM_SET_COMPARE(&htim1, channels[i], 0);
        if (HAL_TIM_PWM_Start(&htim1, channels[i]) != HAL_OK) {
            Error_Handler();
        }
    }

    float target_rpm[4] = {0};

    osDelay(500U);

    const uint32_t pwm_counts = 3600U; //pwm一次计数

    for (;;) {
        while (osMessageQueueGet(RC_Queue, &frame, NULL, 0U) == osOK) {
            last_frame_ms = HAL_GetTick();
        }


        int16_t forward = 0;
        int16_t right = 0;

        // if (frame.online &&
        //     HAL_GetTick() - last_frame_ms < RC_TIMEOUT_MS) {
        //     forward = -frame.axis[1];  // 这一路是前后
        //     right   =  frame.axis[0];  // 这一路是左右
        //     }
        if (frame.online &&
            HAL_GetTick() - last_frame_ms < RC_TIMEOUT_MS &&
            (frame.keys & RC_KEY_W) != 0U) {
            forward = 1000;  // 模拟左摇杆向后拉到底
        }

        chassis_mix(forward, right, target_rpm);

        for (unsigned i = 0; i < motor_count; ++i) {
            float ratio = target_rpm[i] / full_stick_rpm;
            float magnitude = ratio < 0.0f ? -ratio : ratio;
            if (magnitude > 1.0f) {
                magnitude = 1.0f;
            }

            uint32_t drive_ticks = (uint32_t)(
                magnitude * (ratio < 0.0f ? 2400.0f : 2160.0f)
            );

            GPIO_PinState direction = GPIO_PIN_RESET;
            uint32_t compare = drive_ticks;

            if (ratio < 0.0f && drive_ticks > 0U) {
                direction = GPIO_PIN_SET;
                compare = pwm_counts - drive_ticks;
            }

            HAL_GPIO_WritePin(dir_ports[i], dir_pins[i], direction);
            __HAL_TIM_SET_COMPARE(&htim1, channels[i], compare);
        }

        osDelay(10U);
    }
    /* USER CODE END StartChassisCtrlTask */
}