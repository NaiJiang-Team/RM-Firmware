//
// Created by 29491 on 2026/12/17.
//
#ifndef ARM_AUTO_H
#define ARM_AUTO_H
#include <stdint.h>

extern volatile uint8_t g_arm_cmd;      //标记
extern volatile uint8_t g_arm_busy;//标记问问是否进行
extern volatile uint32_t g_arm_stop_ms;      //对外60s停车

void Arm_AutoRun(uint16_t pos[4]);

#endif
