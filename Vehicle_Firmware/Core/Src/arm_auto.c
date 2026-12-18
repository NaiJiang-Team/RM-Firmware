//
// Created by 29491 on 2026/12/17.
//
#include "arm_auto.h"
#include "bus_servo.h"
#include "cmsis_os.h"

volatile uint8_t  g_arm_cmd     = 0U;
volatile uint8_t  g_arm_busy    = 0U;
volatile uint32_t g_arm_stop_ms = 0U;

typedef struct {
    uint16_t p[4];
    uint16_t hold_ms;       //到位后时间
} ArmPose_t;

static const ArmPose_t ARM_PLACE_SEQ[] = {
    { {1650U, 1600U, 1510U, 1510U}, 200U },
    { {1650U, 1700U, 1400U, 1710U}, 200U },
    { {1300U, 1700U, 1400U, 1730U}, 200U },
    { {1300U, 1500U, 1400U, 1400U}, 200U },
};
#define ARM_PLACE_N (sizeof(ARM_PLACE_SEQ) / sizeof(ARM_PLACE_SEQ[0]))      //AI建议加的，的边界
#define ARM_MOVE_MS 1000U

static uint8_t Arm_Stopped(void)
{
    return ((int32_t)(HAL_GetTick() - g_arm_stop_ms) >= 0) ? 1U : 0U;
}

static uint8_t Arm_Wait(uint32_t ms)
{
    uint32_t start = HAL_GetTick();

    while ((uint32_t)(HAL_GetTick() - start) < ms) {
        if (Arm_Stopped() != 0U) {
            return 0U;
        }
        osDelay(5U);
    }
    return (Arm_Stopped() == 0U) ? 1U : 0U;
}

static void Arm_StopAll(void)
{
    uint8_t id;

    for (id = 1U; id <= 4U; id++) {
        BS_Stop(id);
    }
}

static void Arm_SendPose(const uint16_t p[4], uint16_t time_ms)
{
    BS_Cmd_t cmd[4];
    uint8_t i;

    for (i = 0U; i < 4U; i++) {
        cmd[i].id = (uint8_t)(i + 1U);
        cmd[i].pwm = p[i];
        cmd[i].time_ms = time_ms;
    }
    (void)BS_MoveGroup(cmd, 4U);
}

static uint8_t Arm_Step(uint8_t id, uint16_t pwm, uint16_t time_ms, uint32_t wait_ms)
{
    if (Arm_Stopped() != 0U) {
        return 0U;
    }
    BS_Move(id, pwm, time_ms);
    return Arm_Wait(wait_ms);
}

static uint8_t Arm_Retract(uint16_t pos[4])
{
    if (Arm_Step(4U, 980U, 1000U, 1050U) == 0U) { return 0U; }
    pos[3] = 980U;
    if (Arm_Step(3U, 1010U, 1000U, 1050U) == 0U) { return 0U; }
    pos[2] = 1010U;
    if (Arm_Step(2U, 1650U, 500U, 550U) == 0U) { return 0U; }
    pos[1] = 1650U;
    return 1U;
}

void Arm_AutoRun(uint16_t pos[4])
{
    uint8_t i;
    uint8_t j;

    if (Arm_Stopped() != 0U) {
        Arm_StopAll();
        return;
    }

    for (i = 0U; i < ARM_PLACE_N; i++) {    //其实就是4，我用来试一下
        if (Arm_Stopped() != 0U) {
            Arm_StopAll();
            return;
        }
        Arm_SendPose(ARM_PLACE_SEQ[i].p, ARM_MOVE_MS);
        for (j = 0U; j < 4U; j++) {
            pos[j] = ARM_PLACE_SEQ[i].p[j];
        }
        if (Arm_Wait(ARM_MOVE_MS) == 0U) {
            Arm_StopAll();
            return;
        }
        if (Arm_Wait(ARM_PLACE_SEQ[i].hold_ms) == 0U) {
            Arm_StopAll();
            return;
        }
    }

    if (Arm_Retract(pos) == 0U) {
        Arm_StopAll();
        return;
    }
}
