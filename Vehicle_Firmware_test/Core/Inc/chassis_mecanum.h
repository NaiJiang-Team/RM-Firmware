//
// Created by QQZZ on 2026/11/8.
//

/*
 *  @brief 麦轮解算库
 * */

#ifndef RM_C_PROJECT1_CHASSIS_H
#define RM_C_PROJECT1_CHASSIS_H
#define PI 3.1415926f

#define WHEEL_RADIUS  1.0f  // 麦轮半径，单位m
#define HALF_LENGTH  1.0f  // 半车长，单位m
#define HALF_WIDTH    1.0f  // 半车宽，单位m

#define MAX_MOTOR_RPM  500.0f


void Mecanum_Calculate(float vx,float vy,
                       float wz,float target_rpm[4]);
#endif //RM_C_PROJECT1_CHASSIS_H
