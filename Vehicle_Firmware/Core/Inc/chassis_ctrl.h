//
// Created by 29491 on 2026/11/22.
//
#ifndef CHASSIS_CTRL_H
#define CHASSIS_CTRL_H

#include <stdint.h>

/* 自动模式：边走边摆头。forward = 走多快，turn = 车头往哪摆，都是 -1000 ~ +1000 */
void Chassis_Drive(int16_t forward, int16_t turn);

/* 自动模式：原地自转，不前进（直角弯专用）。
   dir = +1 / -1，方向跟 Chassis_Drive 的 turn 正负一致。
   左侧两轮一组、右侧两轮一组反着转，绕车身中心转。 */
void Chassis_Spin(int16_t dir);

/* 立刻停车 */
void Chassis_EStop(void);

uint8_t Chassis_IsAuto(void);


void  Odom_Reset(void);//清零


float Odom_GetMM(void);//得数据


#endif