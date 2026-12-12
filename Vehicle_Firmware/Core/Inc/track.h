#ifndef __TRACK_H
#define __TRACK_H

#include "main.h"

#ifdef __cplusplus
extern "C" {
#endif

// ============================================================
// 五路灰度循迹（结构体版）

//   第1路 最左 = PC8
//   第2路      = PB15
//   第3路 正中 = PB14
//   第4路      = PB13
//   第5路 最右 = PB12

// 模块极性：遇白色输出低电平，遇黑色输出高电平
// ============================================================

// ---------- 5 个探头：一路一个成员，名字就是序号 ----------
typedef struct
{
    uint8_t s1; // 第1路 最左  PC8
    uint8_t s2; // 第2路       PB15
    uint8_t s3; // 第3路 正中  PB14
    uint8_t s4; // 第4路       PB13
    uint8_t s5; // 第5路 最右  PB12
} Track_Sensor_t;

// 每个成员只有两个值：
//   1 = 压到黑线
//   0 = 没压到。

// ---------- 极性 ----------
// 本模块遇黑输出高电平，所以 Track_Read() 里直接比 GPIO_PIN_SET。
// 换"遇黑输出低"的模块时，把 Track_Read() 那 5 处的 GPIO_PIN_SET
// 改成 GPIO_PIN_RESET 就行，不另设宏。

// ---------- 权重 ----------
// 探头排装到车尾时掉头了 180°，所以丝印上的"最左"实际在车体的右边。
// 权重按"实际装在车体的哪一边"给，不按丝印：
//   s1(PC8)  实际在车体右边 → +2.8
//   s5(PB12) 实际在车体左边 → -2.8
// 这样 error > 0 就表示"线在车的右边"，turn > 0 就往右修。
#define W_LEFT2             ( 2.8f) // s1  PC8 ：实际在车体右侧
#define W_LEFT1             ( 1.2f) // s2  PB15
#define W_MID               ( 0.0f) // s3  PB14 正中
#define W_RIGHT1            (-1.2f) // s4  PB13
#define W_RIGHT2            (-2.8f) // s5  PB12：实际在车体左侧

// ---------- PD 参数 ----------
// KP 管"偏多少打多少"，KD 管"偏得快就打得多"（入弯预判）。
// 直线上 error 基本不动，d≈0，所以加大 KD 不会让直线画龙，
// 它只在进弯/出弯那几帧发力 —— 弯道不够狠先加 KD，别急着加 KP。
// KP 加太高会让直线一有 1 格偏差就接近满舵，反而左右摆。

// ★ 实际参数：5 路全加权，权重 ±2.8 / ±1.2 / 0，所以 error 的物理上限是 ±2.8。
//   KP = 0.80 时 |e| ≥ 1.25 就打满舵（单路压外侧探头已经接近满舵），
//   |e| = 1.2（中间两路）给 96%。KD = 0.10，只在进弯/出弯那几帧发力。
//   改权重或 KP 之后这一段的数字要跟着重算，别照旧数字调。
#define TR_KP               0.80f
#define TR_KD               0.002f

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

// 确认过的信号：连续几帧都成立才算（每 10ms 的 Track_Read 推进一帧）
// 状态机用这几个，不要自己再数帧
uint8_t Track_OnLineSeen(void); // 连续 5 帧看到线   = 50ms
uint8_t Track_LostSeen(void); // 连续 5 帧全白     = 50ms

// 直角判定：最左边连续压 2~3 路，或者最右边连续压 2~3 路。
// 两边同时压 >=2 只可能是横线（起跑线/斑马纹），会排除掉。
// 连续 TR_SIDE_FRAMES 帧压到就算成立。
// ★ 现在没人调用：直角改由 auto_state 自己判精确图案 11100 / 00111。
uint8_t Track_SideHit(void);

// 直角往哪边转：Track_SideHit() 成立时有效。
// +1 = 左侧触发，-1 = 右侧触发，0 = 还没触发。
// 用它定方向，不要用 g_tr_error 的符号（加权值会抖）。
// ★ 现在没人调用，同 Track_SideHit。
int8_t  Track_SideDir(void);

// 圆环事件：一次性，读完自动清零，状态机里写一次 if 就行，不会重复触发。
// 0 = 没有事件   1 = 刚判定进环   2 = 刚判定出环（绕回出口）
// ★ 现在不走圆环：没有调用者，事件判出来也没人取。
uint8_t Track_RingEvent(void);

// 环在哪一侧：Track_RingEvent() 返回 1 时有效。
// +1 = s1 那一侧 / -1 = s5 那一侧 / 0 = 还没判定。
// ★ 这是传感器判出来的方向，不要乘 MIR()（场地镜像后它自己会跟着变）。
// ★ 现在不走圆环：同 Track_RingEvent，没有调用者。
int8_t  Track_RingSide(void);

#ifdef __cplusplus
}
#endif

#endif
