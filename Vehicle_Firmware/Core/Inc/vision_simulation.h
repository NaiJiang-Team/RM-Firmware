//
// Created by 29491 on 2026/11/22.
//

#ifndef VISION_H
#define VISION_H

#include <stdint.h>

/* 灯色 */
#define LIGHT_RED      0U
#define LIGHT_GREEN    1U
#define LIGHT_YELLOW   2U

void    Vision_Init(void);
uint8_t Vision_GetRoute(void);
uint8_t Vision_GetLight(void);
void    Vision_ResetLight(void);
uint8_t Vision_RouteReady(void);

/* 1 = 眼睛看到红绿灯了 = 到洞口了。
   状态机靠这个判断"停车等灯"，不靠任何距离/时间。
   以后 OpenMV 接上，这里改成"帧里有红/绿/黄目标"即可，状态机不用动。 */
uint8_t Vision_LightSeen(void);

#endif