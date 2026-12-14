#ifndef __TRACK_H
#define __TRACK_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

//
// 五路灰度循迹（结构体版）

//   第1路 最左 = PC8
//   第2路      = PB15
//   第3路 正中 = PB14
//   第4路      = PB13
//   第5路 最右 = PB12

// 模块极性：遇白色输出低电平，遇黑色输出高电平
//

//  5 个探头
typedef struct
{
    uint8_t s1; // 第1路 最左  PC8
    uint8_t s2; // 第2路       PB15
    uint8_t s3; // 第3路 正中  PB14
    uint8_t s4; // 第4路       PB13
    uint8_t s5; // 第5路 最右  PB12
} Track_Sensor_t;

//   1 = 压到黑线
//   0 = 没压到。

// 权重
//   s1(PC8)  实际在车体右边 → +2.8
//   s5(PB12) 实际在车体左边 → -2.8
// 这样 error > 0 就表示"线在车的右边"，turn > 0 就往右修。
#define W_LEFT2             ( 2.8f) // s1  PC8 ：实际在车体右侧
#define W_LEFT1             ( 1.2f) // s2  PB15
#define W_MID               ( 0.0f) // s3  PB14 正中
#define W_RIGHT1            (-1.2f) // s4  PB13
#define W_RIGHT2            (-2.8f) // s5  PB12：实际在车体左侧

#define TR_KP               0.80f
#define TR_KD               0.001f

// ---------- 输出量程：±1000 = 满舵 ----------
#define TR_TURN_MAX         1000
#define TR_SIDE_FRAMES      10U // 直角：连续 10 帧。★ 现在没人用，见 Track_SideHit 说明
// ---- 圆环六段时序的超时帧数。★ 现在不走圆环：判据没有入口，整套保留备查 ----
#define TR_RING_T_SIDE      40U // 张开 → 合拢：400ms
#define TR_RING_T_MERGE     20U // 合拢 → 单线：200ms
#define TR_RING_T_BACK      30U // 单线 → 再次张开：300ms
#define TR_RING_T_LOCK      60U // 出环后等特征散掉：600ms，超时也强行解锁
#define TR_RING_COOL        40U

// ---------- 对外状态 ----------
extern volatile Track_Sensor_t g_tr; // 5 路电平，1=压黑线
extern volatile float          g_tr_error; // -2.8 ~ +2.8
extern volatile int16_t        g_tr_turn; // -1000 ~ +1000
extern volatile uint8_t        g_tr_lost; // 1 = 脱线
extern volatile uint8_t led_clock; // 圆环出环标志。★ 现在不走圆环：恒为 0，没有人读
// ---------- 函数 ----------
void    Track_Init(void);
void    Track_Read(void);
float   Track_Error(void);
int16_t Track_Control(void);
// 状态判断
uint8_t Track_IsLost(void); // 1 = 五路全白，丢线
uint8_t Track_IsFork(void); // 1 = 四路以上压线，疑似分叉
uint8_t Track_IsOnLine(void); // 1 = 至少一路压线

uint8_t Track_OnLineSeen(void); // 连续 5 帧看到线
uint8_t Track_LostSeen(void); // 连续 5 帧全白


// 直角往哪边转
int8_t  Track_SideDir(void);

uint8_t Track_RingEvent(void);

// 环在哪一侧：Track_RingEvent() 返回 1 时有效

int8_t  Track_RingSide(void);

#ifdef __cplusplus
}
#endif

#endif
