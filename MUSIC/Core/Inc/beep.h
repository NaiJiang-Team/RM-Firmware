//
// Created by 29491 on 2026/11/17.
//

#ifndef __BEEP_H
#define __BEEP_H
#include "stm32f1xx_hal.h"

// PC9 普通GPIO
#define BEEP_PIN    GPIO_PIN_9
#define BEEP_PORT   GPIOC

// C大调音符频率（以后要加旋律时用得上）
#define L1  262
#define L2  294
#define L3  330
#define L4  349
#define L5  392
#define L6  440
#define L7  494

#define M1  523
#define M2  587
#define M3  659
#define M4  698
#define M5  784
#define M6  880
#define M7  988

#define H1  1047
#define H2  1175
#define H3  1319
#define H4  1397
#define H5  1568
#define H6  1760
#define H7  1976

#define REST  0

/* 音符表结构，留给以后的旋律用（当前三种警笛是算出来的，不查表） */
typedef struct
{
    uint16_t tone;
    uint16_t time;
}Note_t;

void BEEP_Init(void);
void BEEP_SetFreq(uint16_t freq);
void BEEP_Stop(void);

/* 三种警笛音效 */
void Play_FireTruck(void);      /* 消防车：呜——呜—— 滑音，约 8.5 秒 */
void Play_Police(void);         /* 警车  ：嘀——嘟—— 慢速双音，约 9.6 秒 */
void Play_Ambulance(void);      /* 救护车：嘀嘟嘀嘟 快速双音，约 8 秒 */

/* 轮流播放：消防车 → 警车 → 救护车，一轮约 29 秒 */
void Play_SirenDemo(void);

/* 《卡农》八音盒版 171 个音符，全长约 2 分 17 秒 */
extern const Note_t Canon[];
extern uint16_t Canon_Cnt;
void Play_Canon(void);

/* 《莫愁乡》 567 个音符，全长约 2 分 09 秒 */
extern const Note_t MoChouXiang[];
extern uint16_t MoChouXiang_Cnt;
void Play_MoChouXiang(void);

#endif
