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

#endif