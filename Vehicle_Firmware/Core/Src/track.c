#include "track.h"

/* ============================================================
 * 5 路探头状态
 *
 *   g_tr.s1 = 第1路 最左  PC8   1=压黑线，0=没压
 *   g_tr.s2 = 第2路       PB15
 *   g_tr.s3 = 第3路 正中  PB14
 *   g_tr.s4 = 第4路       PB13
 *   g_tr.s5 = 第5路 最右  PB12
 * ============================================================ */

volatile Track_Sensor_t g_tr = {0U, 0U, 0U, 0U, 0U};

volatile float   g_tr_error = 0.0f;
volatile int16_t g_tr_turn  = 0;
volatile uint8_t g_tr_lost  = 0U;

/* 上一次的误差，给 D 项用 */
static float s_last_error = 0.0f;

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
}

void Track_Read(void)
{
    /* 一行一个探头，引脚直接写在旁边，不用去查数组。
       括号里是判断："读到的电平是不是黑的电平"，
       比较结果是 1（是）或 0（不是），直接存进结构体。 */
    g_tr.s1 = (uint8_t)(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8)  == TR_BLACK_LEVEL);
    g_tr.s2 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == TR_BLACK_LEVEL);
    g_tr.s3 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == TR_BLACK_LEVEL);
    g_tr.s4 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == TR_BLACK_LEVEL);
    g_tr.s5 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == TR_BLACK_LEVEL);
}

float Track_Error(void)
{
    float   sum = 0.0f;
    uint8_t cnt = 0U;

    /* 五行，每行一个探头 + 它自己的权重，一眼看出哪一路贡献多少 */
    if (g_tr.s1 != 0U) { sum += W_LEFT2;  cnt++; }
    if (g_tr.s2 != 0U) { sum += W_LEFT1;  cnt++; }
    if (g_tr.s3 != 0U) { sum += W_MID;    cnt++; }
    if (g_tr.s4 != 0U) { sum += W_RIGHT1; cnt++; }
    if (g_tr.s5 != 0U) { sum += W_RIGHT2; cnt++; }

    /* 一路都没看见 → 脱线。不清零、不报 0，保持上一次的误差，
       让车按原来的方向继续打，自己把黑线找回来。 */
    if (cnt == 0U)
    {
        g_tr_lost = 1U;
        return g_tr_error;
    }

    g_tr_lost  = 0U;
    g_tr_error = sum / (float)cnt;   /* 取平均，压线越多误差越"柔和" */
    return g_tr_error;
}

int16_t Track_Control(void)
{
    float e;
    float d;
    float turn;

    e = Track_Error();
    d = e - s_last_error;            /* 误差的变化量，D 项用它看趋势 */
    s_last_error = e;

    if (g_tr_lost != 0U)
    {
        /* 脱线：不算 D，把上次的方向放大 1.5 倍，尽快转回来 */
        turn = g_tr_error * TR_KP * 1.5f;
    }
    else
    {
        turn = TR_KP * e + TR_KD * d;
    }

    /* 夹在 -1.0 ~ +1.0，再换算成千分数 */
    if (turn > 1.0f)
    {
        turn = 1.0f;
    }
    if (turn < -1.0f)
    {
        turn = -1.0f;
    }

    g_tr_turn = (int16_t)(turn * (float)TR_TURN_MAX);
    return g_tr_turn;
}

//新加的判断圆环


/* 压到黑线的路数：0~5 */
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

/* 五路全没压线 = 丢线（直角弯、出界、到隧道口） */
uint8_t Track_IsLost(void)
{
    return (Track_CountBlack() == 0U) ? 1U : 0U;
}

/* 四路及以上同时压线 = 分叉 / 圆环入口 / 路口 */
uint8_t Track_IsFork(void)
{
    return (Track_CountBlack() >= 4U) ? 1U : 0U;
}

/* 至少一路压线 = 看得见线 */
uint8_t Track_IsOnLine(void)
{
    return (Track_CountBlack() > 0U) ? 1U : 0U;
}