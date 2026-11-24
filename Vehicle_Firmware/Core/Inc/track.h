#ifndef __TRACK_H
#define __TRACK_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 * 五路灰度循迹（结构体版）
 *
 *   第1路 最左 = PC8
 *   第2路      = PB15
 *   第3路 正中 = PB14
 *   第4路      = PB13
 *   第5路 最右 = PB12
 *
 * 模块极性：遇白色输出低电平，遇黑色输出高电平
 * ============================================================ */

/* ---------- 5 个探头：一路一个成员，名字就是序号 ---------- */
typedef struct
{
    uint8_t s1;    /* 第1路 最左  PC8  */
    uint8_t s2;    /* 第2路       PB15 */
    uint8_t s3;    /* 第3路 正中  PB14 */
    uint8_t s4;    /* 第4路       PB13 */
    uint8_t s5;    /* 第5路 最右  PB12 */
} Track_Sensor_t;

/* 每个成员只有两个值：
     1 = 压到黑线
     0 = 没压到。 */

/* ---------- 极性：读到什么电平算压线 ---------- */
#define TR_BLACK_LEVEL      GPIO_PIN_SET    /* 遇黑输出高（这个模块） */
/* 如果你的模块是"遇黑输出低"，改成 GPIO_PIN_RESET */

/* ---------- 权重：改这里就能调"哪一路偏左偏右" ---------- */
#define W_LEFT2             (-2.0f)         /* 第1路 最左 */
#define W_LEFT1             (-1.0f)         /* 第2路 */
#define W_MID               ( 0.0f)         /* 第3路 正中 */
#define W_RIGHT1            ( 1.0f)         /* 第4路 */
#define W_RIGHT2            ( 2.0f)         /* 第5路 最右 */

/* ---------- PD 参数 ---------- */
#define TR_KP               0.50f
#define TR_KD               0.20f

/* ---------- 输出量程：±1000 = 满舵 ---------- */
#define TR_TURN_MAX         1000

/* ---------- 对外状态 ---------- */
extern volatile Track_Sensor_t g_tr;        /* 5 路电平，1=压黑线 */
extern volatile float          g_tr_error;  /* -2.0 ~ +2.0 */
extern volatile int16_t        g_tr_turn;   /* -1000 ~ +1000 */
extern volatile uint8_t        g_tr_lost;   /* 1 = 脱线 */

/* ---------- 函数 ---------- */
void    Track_Init(void);
void    Track_Read(void);
float   Track_Error(void);
int16_t Track_Control(void);
/* 状态判断 */
uint8_t Track_IsLost(void);      /* 1 = 五路全白，丢线 */
uint8_t Track_IsFork(void);      /* 1 = 四路以上压线，疑似分叉 */
uint8_t Track_IsOnLine(void);    /* 1 = 至少一路压线 */

#ifdef __cplusplus
}
#endif

#endif
