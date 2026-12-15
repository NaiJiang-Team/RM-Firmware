//
// Created by QQZZ on 2026/11/17.
//

#include "cmsis_os.h"
#include "rc_rx.h"
#include"bus_servo.h"

extern osMessageQueueId_t Arm_RC_QueueHandle;
/*持续控制舵机函数，step>0增大 <0减小，每100ms小幅移动实现持续控制*/
static void Servo_Step(uint8_t id,uint16_t *pwm,uint8_t *moving,
    int16_t step,uint16_t min_pwm,uint16_t max_pwm)
{
    if (step!=0) {
        int32_t next =(int32_t)(*pwm) + step;
        if (next< min_pwm) next=min_pwm;
        if (next>max_pwm) next=max_pwm;

        *pwm =(uint16_t)next;
        int32_t lock = osKernelLock();
        BS_Move(id, *pwm, 120U);
        osKernelRestoreLock(lock);
        *moving =1U;
    }
    else if (*moving) {
        int32_t lock = osKernelLock();
        BS_Stop(id);
        osKernelRestoreLock(lock);
        *moving = 0U; //松手即停
    }
}

void StartArmServoCtrlTask(void *argument)
{
    /* USER CODE BEGIN StartArmServoCtrlTask */
    RC_Frame_t frame={0};
    uint32_t last_ms =0U;

    uint16_t pwm1 =1800U,pwm2 =1500U,pwm3 =1100U,pwm4 =1000U;
    uint8_t mov1 = 0U,mov2 = 0U,mov3 = 0U,mov4 = 0U;

    osDelay(500U);
    // HAL_UART_Transmit(&huart2, (uint8_t *)"#255PCSM!", 9U, 50U); //取消自动回中
    BS_Move(4U, pwm4, 1000U);
    osDelay(600U);
    BS_Move(1U, pwm1, 500U);
    osDelay(1100U);
    BS_Move(2U, pwm2, 500U);
    osDelay(600U);
    BS_Move(3U, pwm3, 1000U);
    osDelay(600U);
    BS_Move(4U, pwm4, 1000U);

    for (;;) {
        while (osMessageQueueGet(Arm_RC_QueueHandle,&frame,NULL, 0U) == osOK) {
            last_ms = HAL_GetTick();
        }

        uint8_t online = frame.online &&((HAL_GetTick()-last_ms) < RC_TIMEOUT_MS);

        int16_t step1 = 0,step2 = 0,step3 = 0,step4 = 0;
        if (online) {

            step4 = -frame.axis[2]/32;
            step2 = frame.axis[3]/32;

            if (frame.keys & RC_KEY_S) step3 = 25;
            if (frame.keys & RC_KEY_W) step3 = -25;

            if (frame.keys & RC_KEY_RIGHT) step1 = 25;
            if (frame.keys & RC_KEY_LEFT) step1 = -25;
        }

        Servo_Step(1U,&pwm1,&mov1,step1,1200U,2200U);
        Servo_Step(2U,&pwm2,&mov2,step2,1000U,2000U);
        Servo_Step(3U,&pwm3,&mov3,step3,1000U,2500U);
        Servo_Step(4U,&pwm4,&mov4,step4,1000U,2100U);
        osDelay(100);
        

    }
    /* USER CODE END StartArmServoCtrlTask */
}