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
#include "vision_rx.h"
#include "main.h"
#include <string.h>

#include "usart.h"
//最先是串口的
uint8_t v_rx_byte;
static uint8_t uart_rx_buf[32];
static uint8_t uart_rx_idx =0;
static volatile uint8_t line_ready = 0U;





//用到的
static volatile uint8_t s_route      = 0U;   /* 确认后的号码，0 = 还没确认 */
static uint8_t          s_route_cand = 0U;   /* 候选号码（还没确认的） */
static uint8_t          s_route_same = 0U;   /* 候选连续出现了几次 */
static volatile uint8_t s_light      = LIGHT_NONE;
static uint32_t         tick_color = 0U;
#define VISION_TIMEOUT_MS   300U





void Vision_Init(void)
{
    uart_rx_idx = 0U;                                  /* ① */
    line_ready  = 0U;                                  /* ② */
    s_route      = 0U;                                 /* ③ */
    s_route_cand = 0U;                                 /* ③ 候选清掉 */
    s_route_same = 0U;                                 /* ③ 计数清掉 */
    s_light      = LIGHT_NONE;                         /* ④ */
    tick_color   = 0U;                                 /* ⑥ */

    HAL_UART_Receive_IT(&huart4, &v_rx_byte, 1U);      /* ⑦ */
}



//开始，这是我的精心力作12/3
void Vision_PushByte(uint8_t b)
{
    if (b == (uint8_t)'\r') {
        return;
    }

    if (b == (uint8_t)'\n') {
        if (uart_rx_idx > 0U) {
            uart_rx_buf[uart_rx_idx] = '\0';
            line_ready = 1U;
        }
        uart_rx_idx = 0U;
        return;
    }

    if (uart_rx_idx < (sizeof(uart_rx_buf) - 1U)) {
        uart_rx_buf[uart_rx_idx] = b;
        uart_rx_idx++;
    } else {
        uart_rx_idx = 0U;
    }




}







void Vision_Poll(void)
{
    if (line_ready != 0U) {                //读取到存入，line_ready==1，此时进入
        line_ready = 0U;

        /* 号码牌：整行只有一个 '1'~'3'。
           ★ 连续两次读到同一个数字才确认 —— 视觉偶尔会吐错一次，
             一次就锁死的话，选错路线第一段循迹直接 0 分。 */
        if ((uart_rx_buf[0] >= (uint8_t)'1') && (uart_rx_buf[0] <= (uint8_t)'3') &&
            (uart_rx_buf[1] == '\0')) {

            uint8_t num = (uint8_t)(uart_rx_buf[0] - (uint8_t)'0');   /* 字符转数字 */

            if (s_route == 0U) {                 /* 还没确认过才处理 */
                if (num == s_route_cand) {
                    if (s_route_same < 255U) { s_route_same++; }
                } else {
                    s_route_cand = num;          /* 换了数字，候选重来 */
                    s_route_same = 0U;
                }

                if (s_route_same >= 1U) {        /* 第二次读到同一个 → 确认 */
                    s_route = s_route_cand;
                }
            }
        }
        else if (strcmp((char *)uart_rx_buf, "GREEN") == 0) {
            s_light    = LIGHT_GREEN;
            tick_color = HAL_GetTick();
        }
        else if (strcmp((char *)uart_rx_buf, "RED") == 0) {
            s_light    = LIGHT_RED;
            tick_color = HAL_GetTick();
        }
        else if (strcmp((char *)uart_rx_buf, "YELLOW") == 0) {
            s_light    = LIGHT_YELLOW;
            tick_color = HAL_GetTick();
        }
    }

    /* 号码牌一局只显示一个数，确认后就一直有效，所以不做过期。
       灯是真的会变，必须有过期 —— 视觉断了要知道。 */
    if ((s_light != LIGHT_NONE) && ((HAL_GetTick() - tick_color) > VISION_TIMEOUT_MS)) {
        s_light = LIGHT_NONE;
    }
}

uint8_t Vision_GetRoute(void)    { return s_route; }
uint8_t Vision_RouteReady(void)  { return (s_route != 0U) ? 1U : 0U; }
uint8_t Vision_GetLight(void)    { return s_light; }
uint8_t Vision_LightSeen(void)   { return (s_light != LIGHT_NONE) ? 1U : 0U; }
void    Vision_ResetLight(void)  { s_light = LIGHT_NONE; tick_color = 0U; }   
