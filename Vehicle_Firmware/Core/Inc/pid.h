//
// Created by QQZZ on 2026/11/2.
//

#ifndef RM_C_PROJECT1_PID_H
#define RM_C_PROJECT1_PID_H
#include "stdint.h"

#define KP1 25.0f
#define KI1 5.0f
#define KD1 0.0f

#define KP2 25.0f
#define KI2 5.0f
#define KD2 0.0f

#define KP3 25.0f
#define KI3 5.0f
#define KD3 0.0f

#define KP4 25.0f
#define KI4 5.0f
#define KD4 0.0f

#define MAX_OUTPUT 1800.0f
#define MAX_INTE 1000.0f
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
