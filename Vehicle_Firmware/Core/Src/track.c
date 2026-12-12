#include "track.h"

// 5 路探头状态

//   g_tr.s1 = 第1路 最左  PC8   1=压黑线，0=没压
//   g_tr.s2 = 第2路       PB15
//   g_tr.s3 = 第3路 正中  PB14
//   g_tr.s4 = 第4路       PB13
//   g_tr.s5 = 第5路 最右  PB12
//

volatile Track_Sensor_t g_tr = {0U, 0U, 0U, 0U, 0U};

volatile float   g_tr_error = 0.0f;
volatile int16_t g_tr_turn  = 0;
volatile uint8_t g_tr_lost  = 0U;

// 上一次的误差，给 D 项用
static float s_last_error = 0.0f;

// 上一次真正算出来的转向量（千分数）。
// 全白的时候用它原样输出，让车顺着刚才的修正方向滑过去，
// 而不是像以前那样一丢线就打死方向。
static int16_t s_last_turn = 0;

// 连续帧计数：Track_Read 每调一次推进一帧（状态机里是 10ms 一次）
// 看到线 5 帧、丢线 5 帧，才算数
static uint8_t s_on_cnt   = 0U;
static uint8_t s_lost_cnt = 0U;
static uint8_t s_side_cnt = 0U; // 直角：连续压线的帧数
static uint8_t s_side_dir = 0U; // 结论方向：1 左侧 / 2 右侧（多数表决出来的）
static uint8_t s_left_n   = 0U; // 这段连续帧里，左侧报了几次
static uint8_t s_right_n  = 0U; // 这段连续帧里，右侧报了几次
static uint8_t s_on_ok    = 0U;
static uint8_t s_lost_ok  = 0U;
static uint8_t s_side_ok  = 0U;

// ---------------- 圆环：六段时序识别器 ----------------
// 不是判"某一帧长什么样"，是判"这几帧按顺序出没出现"。
// 因为入口的张力和出口的张开图案完全一样，只有中间经历过
// 合拢→单线这个过程，才能证明脚下这个是圆环。
static uint8_t s_ring_st   = 0U; // 0 IDLE / 1 SIDE（张开） / 2 MERGE（合拢） / 3 BACK（等再张开） / 5 LOCK
static uint8_t s_ring_side = 0U; // 张开在 s1 侧 = 1，在 s5 侧 = 2
static uint8_t s_ring_c    = 0U; // 当前这一段连续成立了几帧
static uint8_t s_ring_to   = 0U; // 当前这一段已经等了多少帧（超时就作废）
static uint8_t s_ring_in   = 0U; // 已经在环里了：再看到张开就是出口
static uint8_t s_ring_ev   = 0U; // 待取事件：0 无 / 1 刚进环 / 2 刚出环
static uint8_t s_ring_cool = 0U; // 进环后的冷却期：拐弯时图案会乱，先别判出口

volatile uint8_t led_clock = 0U; // 圆环出环标志。★ 现在不走圆环：恒为 0，没人读


static uint8_t Track_CountBlack(void);

void Track_Init(void)
{
    g_tr.s1 = 0U;
    g_tr.s2 = 0U;
    g_tr.s3 = 0U;
    g_tr.s4 = 0U;
    g_tr.s5 = 0U;

    g_tr_error   = 0.0f;
    g_tr_turn    = 0;
    g_tr_lost    = 0U;
    s_last_error = 0.0f;
    s_last_turn  = 0;

    s_on_cnt   = 0U;
    s_lost_cnt = 0U;
    s_on_ok    = 0U;
    s_lost_ok  = 0U;

    s_side_cnt = 0U;
    s_side_dir = 0U;
    s_side_ok  = 0U;
    s_left_n   = 0U;
    s_right_n  = 0U;

    s_ring_st   = 0U;
    s_ring_side = 0U;
    s_ring_c    = 0U;
    s_ring_to   = 0U;
    s_ring_in   = 0U;
    s_ring_ev   = 0U;
    s_ring_cool = 0U;
}

void Track_Read(void)
{
    g_tr.s1 = (uint8_t)(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8)  == GPIO_PIN_SET);
    g_tr.s2 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_SET);
    g_tr.s3 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_SET);
    g_tr.s4 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_SET);
    g_tr.s5 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_SET);

    {
        uint8_t n = Track_CountBlack();

        if (n > 0U)  { if (s_on_cnt   < 255U) { s_on_cnt++;   } } else { s_on_cnt   = 0U; }
        if (n == 0U) { if (s_lost_cnt < 255U) { s_lost_cnt++; } } else { s_lost_cnt = 0U; }

        s_on_ok   = (s_on_cnt   >= 5U) ? 1U : 0U;
        s_lost_ok = (s_lost_cnt >= 5U) ? 1U : 0U;

        {
            uint8_t left_run  = 0U; // 最左边连续压了几路：0/1/2/3
            uint8_t right_run = 0U; // 最右边连续压了几路：0/1/2/3
            uint8_t side      = 0U;

            if (g_tr.s1 != 0U) {
                left_run = 1U;
                if (g_tr.s2 != 0U) {
                    left_run = 2U;
                    if (g_tr.s3 != 0U) { left_run = 3U; }
                }
            }
            if (g_tr.s5 != 0U) {
                right_run = 1U;
                if (g_tr.s4 != 0U) {
                    right_run = 2U;
                    if (g_tr.s3 != 0U) { right_run = 3U; }
                }
            }

            if ((left_run  >= 2U) && (right_run < 2U)) { side = 1U; } // 左侧
            if ((right_run >= 2U) && (left_run  < 2U)) { side = 2U; } // 右侧

            if (side != 0U) {
                if (s_side_cnt < 255U) { s_side_cnt++; }

                if (side == 1U) { if (s_left_n  < 255U) { s_left_n++;  } }
                else            { if (s_right_n < 255U) { s_right_n++; } }

                if (s_left_n > s_right_n)      { s_side_dir = 1U; }
                else if (s_right_n > s_left_n) { s_side_dir = 2U; }
                // 平局：s_side_dir 保持不动
            } else {
                s_side_cnt = 0U;
                s_left_n   = 0U;
                s_right_n  = 0U;
            }

            s_side_ok = (s_side_cnt >= TR_SIDE_FRAMES) ? 1U : 0U;
        }

        {
            // ② / ⑥
            uint8_t a2 = ((g_tr.s3 != 0U) && (g_tr.s1 != 0U) && (g_tr.s2 == 0U)) ? 1U : 0U;
            uint8_t b2 = ((g_tr.s3 != 0U) && (g_tr.s5 != 0U) && (g_tr.s4 == 0U)) ? 1U : 0U;

            // ④ 最外灭了，只剩中间 + 相邻一路
            uint8_t a4 = ((g_tr.s1 == 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U)) ? 1U : 0U;
            uint8_t b4 = ((g_tr.s5 == 0U) && (g_tr.s4 != 0U) && (g_tr.s3 != 0U)) ? 1U : 0U;

            // ⑤ 只剩 s3 一路
            uint8_t mid1 = ((n == 1U) && (g_tr.s3 != 0U)) ? 1U : 0U;


        }
    }
}

float Track_Error(void)
{
    float   sum = 0.0f;
    uint8_t cnt = 0U;

    if (g_tr.s1 != 0U) { sum += W_LEFT2;  cnt++; }
    if (g_tr.s2 != 0U) { sum += W_LEFT1;  cnt++; }
    if (g_tr.s3 != 0U) { sum += W_MID;    cnt++; }
    if (g_tr.s4 != 0U) { sum += W_RIGHT1; cnt++; }
    if (g_tr.s5 != 0U) { sum += W_RIGHT2; cnt++; }

    // 一路都没看见 → 脱线。
    // 不清零、不报 0，保持上一次的误差，让车按原方向继续修。
    if (cnt == 0U)
    {
        g_tr_lost = 1U;
        return g_tr_error;
    }

    // 五路全压（整块黑）：+2 +1 0 -1 -2 抵消成 0，车会以为"我正对线"
    // 然后直冲出去。只有这种"真的分不清哪边"才保持上一次的方向。
    if ((cnt >= 5U) && (sum > -0.01f) && (sum < 0.01f))
    {
        g_tr_lost = 0U;
        return g_tr_error;
    }

    g_tr_lost  = 0U;
    g_tr_error = sum / (float)cnt; // 取平均：单路 ±1~±2，相邻两路 ±0.5~±1.5
    return g_tr_error;
}

int16_t Track_Control(void)
{
    float e;
    float d;
    float turn;

    e = Track_Error();
    d = e - s_last_error; // 误差的变化量，D 项用它看趋势
    s_last_error = e;

    if (g_tr_lost != 0U)
    {
        // 丢没丢线
        turn = (float)s_last_turn / (float)TR_TURN_MAX;
    }
    else
    {
        turn = TR_KP * e + TR_KD * d;
    }

    // 夹在 -1.0 ~ +1.0，再换算成千分数
    if (turn > 1.0f)
    {
        turn = 1.0f;
    }
    if (turn < -1.0f)
    {
        turn = -1.0f;
    }

    g_tr_turn = (int16_t)(turn * (float)TR_TURN_MAX);
    s_last_turn = g_tr_turn; // 记住这一帧的方向，下一帧全白时原样用
    return g_tr_turn;
}

//下面几个是路数统计与判据函数，被 auto_state 直接调用


// 压到黑线的路数：0~5
static uint8_t Track_CountBlack(void)
{
    uint8_t n = 0U;

    if (g_tr.s1 != 0U) { n++; }
    if (g_tr.s2 != 0U) { n++; }
    if (g_tr.s3 != 0U) { n++; }
    if (g_tr.s4 != 0U) { n++; }
    if (g_tr.s5 != 0U) { n++; }

    return n;
}

// 五路全没压线 = 丢线（直角弯、出界、到隧道口）
uint8_t Track_IsLost(void)
{
    return (Track_CountBlack() == 0U) ? 1U : 0U;
}

// 四路及以上同时压线 = 分叉 / 圆环入口 / 路口
uint8_t Track_IsFork(void)
{
    return (Track_CountBlack() >= 4U) ? 1U : 0U;
}

// 至少一路压线 = 看得见线
uint8_t Track_IsOnLine(void)
{
    return (Track_CountBlack() > 0U) ? 1U : 0U;
}
int8_t Track_SideDir(void)
{
    if (s_side_ok == 0U) {
        return 0;
    }
    return (s_side_dir == 1U) ? (+1) : (-1);
}

// 圆环事件：读完自动清零，所以状态机里只写一次 if 就行，不会重复触发。
// 0 = 没有  1 = 刚判定进环  2 = 刚判定出环
uint8_t Track_RingEvent(void)
{
    uint8_t e = s_ring_ev;
    s_ring_ev = 0U;
    return e;
}

// 环在哪一侧：+1 = s1 那侧 / -1 = s5 那侧 / 0 还没判定
// ★ 这个是传感器判出来的，不要乘 MIR()，场地镜像后它自己会跟着变
int8_t Track_RingSide(void)
{
    if (s_ring_side == 1U) { return (+1); }
    if (s_ring_side == 2U) { return (-1); }
    return 0;
}

// 连续 5 帧看到线
uint8_t Track_OnLineSeen(void)
{
    return s_on_ok;
}

// 连续 5 帧全白
uint8_t Track_LostSeen(void)
{
    return s_lost_ok;
}