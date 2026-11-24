//
// Created by 29491 on 2026/11/22.
//
/*
 * 视觉模块 —— 现在全是模拟。
 * 等 OpenMV 好了只改这个文件内部，状态机一行都不用动。
 *
 * 以后接 UART4：在 Vision_Init 里开接收中断，
 * 收到 '1'/'2'/'3' 填 s_route，收到 'R'/'G'/'Y' 填 s_light，
 * 然后把下面两个 Get 函数改成返回接收到的值就行。
 */
#include "vision_simulation.h"
#include "main.h"

static uint8_t  s_route       = 1U;     /* 先写死 1 号线 */
static uint8_t  s_route_ready = 1U;
static uint32_t s_light_t0    = 0U;

void Vision_Init(void)
{
    s_route       = 1U;        /* ← 现场改这里试 2 号、3 号 */
    s_route_ready = 1U;
    s_light_t0    = HAL_GetTick();
}

uint8_t Vision_GetRoute(void)  
{ return s_route; }
uint8_t Vision_RouteReady(void)
{ return s_route_ready; }

void Vision_ResetLight(void)
{
    s_light_t0 = HAL_GetTick();
}

/*
 * 灯序：红 4 秒 → 绿 4 秒 → 黄 2 秒，10 秒一轮
 * 规则要求红绿各 3~5 秒、绿后黄 2 秒，这个值在范围内
 */
uint8_t Vision_GetLight(void)
{
    uint32_t t = (HAL_GetTick() - s_light_t0) % 10000U;

    if (t < 4000U)      { return LIGHT_RED;    }
    else if (t < 8000U) { return LIGHT_GREEN;  }
    else                { return LIGHT_YELLOW; }
}