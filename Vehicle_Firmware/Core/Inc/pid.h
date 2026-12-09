//
// Created by QQZZ on 2026/11/2.
//

#ifndef RM_C_PROJECT1_PID_H
#define RM_C_PROJECT1_PID_H
#include "stdint.h"

#define KP1 8.5f
#define KI1 35.0f
#define KD1 0.0f

#define RKP1 20.0f
#define RKI1 27.0f
#define RKD1 0.0f

#define KP2 8.0f
#define KI2 30.0f
#define KD2 0.0f

#define RKP2 25.0f
#define RKI2 25.0f
#define RKD2 0.0f

#define KP3 8.0f
#define KI3 45.0f
#define KD3 0.0f

#define RKP3 20.0f
#define RKI3 30.0f
#define RKD3 0.0f

#define KP4 6.0f
#define KI4 30.0f
#define KD4 0.0f

#define RKP4 20.0f
#define RKI4 30.0f
#define RKD4 0.0f

#define MAX_OUTPUT 1800.0f
/* 积分限幅 300（占 2800 的 10.7%）。
   原来是 1000（36%）：速度 35 时前馈只要 98（3.5%），积分却是它的 10 倍，
   车就靠积分在跑，而且一路加速顶到限幅 —— 这就是"越跑越快"。
   300 的取法：比前馈大得多（积分还能正常工作、消稳态误差），
   但又不足以让车脱离前馈自己乱跑。速度上限落在 14% 占空比附近。
   想更快可以往上给到 500；但别回到 1000。 */
#define MAX_INTE 800.0f
typedef struct {
    float kp;
    float ki;
    float kd;

    float target;
    float feedback;

    float error;
    float last_error;

    float max_output;
    float integral_limit;

    float integral;
    float output;
    uint8_t first_calc;

}PID_t;

void PID_Init(PID_t *pid,float kp,float ki,float kd,
    float max_output,float integral_limit);
float PID_Calc(PID_t *pid,float dt);
void PID_Reset(PID_t *pid);
#endif //RM_C_PROJECT1_PID_H
