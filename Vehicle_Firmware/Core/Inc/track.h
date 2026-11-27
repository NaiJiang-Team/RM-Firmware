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
#define W_LEFT1             ( 1.6f)         /* s2  PB15 */
#define W_MID               ( 0.0f)         /* s3  PB14 正中 */
#define W_RIGHT1            (-1.6f)         /* s4  PB13 */
#define W_RIGHT2            (-2.0f)         /* s5  PB12：实际在车体左侧 */

/* ---------- PD 参数 ----------
   KP 管"偏多少打多少"，KD 管"偏得快就打得多"（入弯预判）。
   直线上 error 基本不动，d≈0，所以加大 KD 不会让直线画龙，
   它只在进弯/出弯那几帧发力 —— 弯道不够狠先加 KD，别急着加 KP。
   KP 加太高会让直线一有 1 格偏差就接近满舵，反而左右摆。

   ★ 现在 5 路全部参与加权，error 的物理上限回到 ±2.0（s1 或 s5 单独压线），
     所以 KP 用 0.70：error ±2 附近就满舵，±1 给半舵。
     如果只用中间三路（error 上限 ±1.0），KP 必须提到 1.00 才用得上满舵那一档。 */
#define TR_KP               0.70f
#define TR_KD               0.30f

/* ---------- 输出量程：±1000 = 满舵 ---------- */
#define TR_TURN_MAX         1000

/* ---------- 直角判定：最外侧 + 相邻同时压线，要连续多少帧 ----------
   现场量的：s1~s2 间距 ≈ 20mm，线宽 ≈ 20mm，两者几乎相等，
   属于"临界"几何。这意味着车在直线上横偏、线正好落在 s1 和 s2
   中间时，两路会同时亮 —— 光斑直径约 5mm，这个误判窗口有 5mm 宽。

   速度 35（约 4.6cm/s = 0.046mm/ms）下：
     走完 5mm 误判窗口要 ≈ 110ms
     直角黑区（折角那块 20×20mm）能撑 ≈ 430ms
   所以确认时间取 100ms（10 帧）：能滤掉横偏误判，又远小于直角持续时间。

   如果直角处不转        → 降到 6（60ms）
   如果直线上一顿一顿乱转 → 加到 14（140ms）

   注意这个帧数是按低速定的。以后提速（比如指令 200 以上）时，
   5mm 窗口只要 25ms 就走完了，10 帧会变成"走 20mm 才确认"，
   可能超出直角黑区长度 → 那时要按速度把这个值除以 2~3。 */
#define TR_SIDE_FRAMES      10U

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

/* 直角判定：最左边连续压 2~3 路，或者最右边连续压 2~3 路。
   两边同时压 >=2 只可能是横线（起跑线/斑马纹），会排除掉。
   连续 TR_SIDE_FRAMES 帧压到就算成立。 */
uint8_t Track_SideHit(void);

/* 直角往哪边转：Track_SideHit() 成立时有效。
   +1 = 左侧触发，-1 = 右侧触发，0 = 还没触发。
   用它定方向，不要用 g_tr_error 的符号（加权值会抖）。 */
int8_t  Track_SideDir(void);

#ifdef __cplusplus
}
#endif

#endif
