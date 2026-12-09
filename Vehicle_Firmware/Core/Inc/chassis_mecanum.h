//
// Created by QQZZ on 2026/11/8.
//

/*
 *  @brief 麦轮解算库
 * */

#ifndef RM_C_PROJECT1_CHASSIS_H
#define RM_C_PROJECT1_CHASSIS_H
#define PI 3.1415926f

#define WHEEL_RADIUS  0.02545f  // 麦轮半径，单位m
#define HALF_LENGTH  0.06650f  // 半车长，单位m
#define HALF_WIDTH    0.09900f  // 半车宽，单位m

# define  PWM_COUNTS  3600U

#define MAX_MOTOR_RPM  500.0f

#define TARGET_SPEED_MAX 187.6f //推满时PID目标转速 单位：rpm
#define TURN_WZ 1.20f //旋转系数

#define FRONT_MAX 3400.0f //上限
#define BACK_MAX 1050.0f

#define FRONT_FF 3200.0f //前馈 和上限独立出来
#define BACK_FF 800.0f


void Mecanum_Calculate(float vx,float vy,
                       float wz,float target_rpm[4]);
#endif //RM_C_PROJECT1_CHASSIS_H
