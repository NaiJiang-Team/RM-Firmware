//
// Created by QQZZ on 2026/11/8.
//

//@brief 麦轮解算库函数 复用之前写的伪代码

    
#include "chassis_mecanum.h"
#include <math.h>

void Mecanum_Calculate(float vx,
                       float vy,
                       float wz,
                       float target_rpm[4])
{
    float k = HALF_LENGTH + HALF_WIDTH;

    float rpm_ratio = 60.0f / (2.0f * PI * WHEEL_RADIUS);

    // 麦轮逆运动学解算
    // 坐标系：X向右为正，Y向前为正
    // 电机顺序：左前、右前、左后、右后

    // 麦轮逆运动学解算
    target_rpm[0] = ( vx + vy - k * wz) * rpm_ratio; //左前
    target_rpm[1] = (-vx + vy + k * wz) * rpm_ratio; //右前

    target_rpm[2] = (-vx + vy - k * wz) * rpm_ratio; //左后
    target_rpm[3] = ( vx + vy + k * wz) * rpm_ratio; //右后

    // 获取最大目标转速
    float max_rpm = 0.0f;

    for (int i = 0; i < 4; i++)
    {
        if (fabsf(target_rpm[i]) > max_rpm)
        {
            max_rpm = fabsf(target_rpm[i]);
        }
    }

    // 等比例限幅
    if (max_rpm > MAX_MOTOR_RPM)
    {
        float scale = MAX_MOTOR_RPM / max_rpm;

        for (int i = 0; i < 4; i++)
        {
            target_rpm[i] *= scale;
        }
    }
}