//
// Created by 29491 on 2026/11/22.
//
#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

#include <stdint.h>

/* 自动模式给底盘下命令，量纲 -1000 ~ +1000，行进坐标系 */
void Chassis_Drive(int16_t forward, int16_t right);

/* 立刻停车 */
void Chassis_EStop(void);

/* 累计里程，单位 mm，只读 */
extern volatile uint32_t g_odom_mm;

/* 清零里程，切状态时用 */
#define CHASSIS_ODOM_CLEAR()   do { g_odom_mm = 0U; } while (0)

#endif