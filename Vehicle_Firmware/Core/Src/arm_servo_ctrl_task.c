#include "cmsis_os.h"
#include "rc_rx.h"
#include "bus_servo.h"
#include "arm_auto.h"

extern osMessageQueueId_t Arm_RC_QueueHandle;

#define ARM_TICK_MS  20U   /* 20ms 扫描一次，松手 20ms 内立刻刹停 */

/* 连续运动控制：
 *   new_dir : +1 往 max_pwm 转，-1 往 min_pwm 转，0 松手即停
 *   speed   : 目标角速度，单位 脉宽/秒（如 300 ≈ 40°/秒，200 ≈ 27°/秒）
 */
static void Servo_Run(uint8_t id, uint16_t *pwm, int8_t *dir,
                      int8_t new_dir, uint16_t min_pwm, uint16_t max_pwm,
                      uint16_t speed)
{
    /* 1. 方向发生变化时，才发一次串口指令 */
    if (new_dir != *dir)
    {
        int32_t lock = osKernelLock(); //暂停切换任务
        if (new_dir == 0)
        {
            BS_Stop(id);                       //松手即停
            osKernelRestoreLock(lock);
            osDelay(2U); //隔2s后再发第二次指令（丢包保护）

            lock = osKernelLock();
            BS_Stop(id);
            osKernelRestoreLock(lock);
        }
        else
        {
            uint16_t target = (new_dir > 0) ? max_pwm : min_pwm;
            uint16_t dist   = (target > *pwm) ? (target - *pwm) : (*pwm - target);
            uint32_t t_ms   = (uint32_t)dist * 1000U / speed;
            if (t_ms < 150U) t_ms = 150U;      /* 保底时间：防估算误差导致动不了或猛甩 */
            if (t_ms > 9999U) t_ms = 9999U;

            BS_Move(id, target, (uint16_t)t_ms);  //只发一次 防止丢包造成卡顿
            osKernelRestoreLock(lock);
            osDelay(2U);
            lock = osKernelLock();
            BS_Move(id, target, (uint16_t)t_ms);
            osKernelRestoreLock(lock);

        }
        // osKernelRestoreLock(lock); //恢复调度器 解除暂停限制
        *dir = new_dir;
    }

    /* 2. 正在运动期间：不发串口，只在内存里估算当前位置（供下次算时间用） */
    if (*dir != 0)
    {
        int32_t step = (int32_t)((uint32_t)speed * ARM_TICK_MS / 1000U);
        int32_t next = (int32_t)(*pwm) + (*dir > 0 ? step : -step);
        if (next < min_pwm) next = min_pwm;
        if (next > max_pwm) next = max_pwm;
        *pwm = (uint16_t)next;
    }
}

void StartArmServoCtrlTask(void *argument)
{
    RC_Frame_t frame = {0};
    uint32_t last_ms = 0U;

    /* 初始姿态 */
    uint16_t pwm1 = 1500U, pwm2 = 1600U, pwm3 = 1010U, pwm4 = 980U;
    /* 当前运动方向*/
    int8_t   dir1 = 0,     dir2 = 0,     dir3 = 0,     dir4 = 0;

    /* 上电依次归位（留足时间错开电流） */
    osDelay(600U);
    BS_Move(4U, pwm4, 1000U);
    osDelay(1100U);
    BS_Move(1U, pwm1, 500U);
    osDelay(600U);
    BS_Move(2U, pwm2, 500U);
    osDelay(600U);
    BS_Move(3U, pwm3, 1000U);
    osDelay(1100U);

    /* 清掉归位期间积压的旧遥控帧 */
    while (osMessageQueueGet(Arm_RC_QueueHandle, &frame, NULL, 0U) == osOK) {}
    frame.online = 0U;

    for (;;)
    {
        if (g_arm_cmd != 0U)
        {
            uint16_t pos[4];

            pos[0] = pwm1;
            pos[1] = pwm2;
            pos[2] = pwm3;
            pos[3] = pwm4;
            g_arm_cmd = 0U;
            g_arm_busy = 1U;
            Arm_AutoRun(pos);
            pwm1 = pos[0];
            pwm2 = pos[1];
            pwm3 = pos[2];
            pwm4 = pos[3];
            dir1 = 0; dir2 = 0; dir3 = 0; dir4 = 0;
            g_arm_busy = 0U;
            while (osMessageQueueGet(Arm_RC_QueueHandle, &frame, NULL, 0U) == osOK) {}
            frame.online = 0U;
            last_ms = HAL_GetTick();
            continue;
        }

        uint16_t pressed_all = 0U;
        while (osMessageQueueGet(Arm_RC_QueueHandle, &frame, NULL, 0U) == osOK)
        {
            pressed_all |= frame.pressed; //只读上升沿，防止预设角舵机来回动
            last_ms = HAL_GetTick();
        }

        uint8_t online = frame.online && ((HAL_GetTick() - last_ms) < RC_TIMEOUT_MS);

        int8_t d1 = 0, d2 = 0, d3 = 0, d4 = 0;
        if (online)
        {
            /* 摇杆：超过死区（axis != 0）就给方向 +1 / -1 */
            if ((frame.keys & RC_KEY_RIGHT) && !(frame.keys & RC_KEY_LEFT)) d1 = 1;
            if ((frame.keys & RC_KEY_LEFT) && !(frame.keys & RC_KEY_RIGHT)) d1 = -1;



            /* 按键：同时按下时互锁为 0 */
            if ((frame.keys & RC_KEY_S) && !(frame.keys & RC_KEY_D)) d3 = -1;
            if ((frame.keys & RC_KEY_W) && !(frame.keys & RC_KEY_S)) d3 = 1;

            if ((frame.keys & RC_KEY_UP) && !(frame.keys & RC_KEY_DOWN)) d4 = 1;
            if ((frame.keys & RC_KEY_DOWN) && !(frame.keys & RC_KEY_UP)) d4 = -1;

            if (frame.axis[2] > 0) d2 = -1;                     //操作手火热改键位
            else if (frame.axis[2] < 0) d2 = 1;
        }
        /*预设角电控
         * 因为做预设的时候夹爪还没优化 所以就先把夹爪的代码注释了
         */
        if (online && ((pressed_all & RC_KEY_1) != 0U)) //收纳预设角
        {
            // pwm1 = 2000U,
            pwm2 = 1650U, pwm3 = 1010U, pwm4 = 980U;
            dir1 = 0;     dir2 = 0;     dir3 = 0;     dir4 = 0;

            BS_Move(4U, pwm4, 1000U); osDelay(1050U);
            BS_Move(3U, pwm3, 1000U); osDelay(1050U);
            BS_Move(2U, pwm2, 500U); osDelay(550U);
            // BS_Move(1U, pwm1, 500U); osDelay(550U);

            while (osMessageQueueGet(Arm_RC_QueueHandle, &frame, NULL, 0U) == osOK) {}
            continue;
            }
        if (online && ((pressed_all & RC_KEY_2) != 0U)) //夹取预设角1
        {
            pwm1 = 2000U,pwm2 = 1600U, pwm3 = 1410U, pwm4 = 1700U;
            dir1 = 0;     dir2 = 0;     dir3 = 0;     dir4 = 0;

            BS_Move(3U, pwm3, 1000U); osDelay(1050U);
            BS_Move(1U, pwm1, 500U); osDelay(550U);
            BS_Move(4U, pwm4, 1000U); osDelay(1050U);
            BS_Move(2U, pwm2, 500U); osDelay(550U);


            while (osMessageQueueGet(Arm_RC_QueueHandle, &frame, NULL, 0U) == osOK) {}
            continue;
        }
        if (online && ((pressed_all & RC_KEY_4) != 0U)) //夹取预设角2
        {
            pwm1 = 1300U,pwm2 = 1600U, pwm3 = 1410U, pwm4 = 1700U;
            dir1 = 0;     dir2 = 0;     dir3 = 0;     dir4 = 0;

            BS_Move(3U, pwm3, 1000U); osDelay(1050U);
            BS_Move(1U, pwm1, 500U); osDelay(550U);
            BS_Move(4U, pwm4, 1000U); osDelay(1050U);
            // BS_Move(2U, pwm2, 500U); osDelay(550U);
            pwm2 = 950U, pwm3 = 1310U, pwm4 = 1900U;
            BS_Move(2U, pwm2, 500U); osDelay(550U);
            BS_Move(4U, pwm4, 500U); osDelay(550U);
            BS_Move(3U, pwm3, 500U); osDelay(550U);


            while (osMessageQueueGet(Arm_RC_QueueHandle, &frame, NULL, 0U) == osOK) {}
            continue;
        }
        /* 最后一个参数是速度（脉宽/秒）：觉得快改小、觉得慢改大 */
        Servo_Run(1U, &pwm1, &dir1, d1, 1250U, 2150U, 250U);
        Servo_Run(2U, &pwm2, &dir2, d2, 1000U, 2000U, 300U);
        Servo_Run(3U, &pwm3, &dir3, d3,  800U, 2500U, 250U);
        Servo_Run(4U, &pwm4, &dir4, d4, 870U, 2100U, 300U);

        osDelay(ARM_TICK_MS);
    }
}