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

/* ---------- 权重 ----------
   探头排装到车尾时掉头了 180°，所以丝印上的"最左"实际在车体的右边。
   权重按"实际装在车体的哪一边"给，不按丝印：
     s1(PC8)  实际在车体右边 → +2
     s5(PB12) 实际在车体左边 → -2
   这样 error > 0 就表示"线在车的右边"，turn > 0 就往右修。 */
#define W_LEFT2             ( 2.0f)         /* s1  PC8 ：实际在车体右侧 */
#define W_LEFT1             ( 1.0f)         /* s2  PB15 */
#define W_MID               ( 0.0f)         /* s3  PB14 正中 */
#define W_RIGHT1            (-1.0f)         /* s4  PB13 */
#define W_RIGHT2            (-2.0f)         /* s5  PB12：实际在车体左侧 */

/* ---------- PD 参数 ----------
   KP 管"偏多少打多少"，KD 管"偏得快就打得多"（入弯预判）。
   直线上 error 基本不动，d≈0，所以加大 KD 不会让直线画龙，
   它只在进弯/出弯那几帧发力 —— 弯道不够狠先加 KD，别急着加 KP。
   KP 加太高会让直线一有 1 格偏差就接近满舵，反而左右摆。 */
#define TR_KP               0.70f
#define TR_KD               0.30f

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

/* 确认过的信号：连续几帧都成立才算（每 10ms 的 Track_Read 推进一帧）
   状态机用这三个，不要自己再数帧 */
uint8_t Track_OnLineSeen(void);  /* 连续 5 帧看到线   = 50ms */
uint8_t Track_ForkSeen(void);    /* 连续 3 帧压 4 路以上 = 30ms */
uint8_t Track_LostSeen(void);    /* 连续 5 帧全白     = 50ms */

#ifdef __cplusplus
}
#endif

#endif
