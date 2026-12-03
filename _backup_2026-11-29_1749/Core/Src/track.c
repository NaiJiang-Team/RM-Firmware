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

/* 上一次真正算出来的转向量（千分数）。
   全白的时候用它原样输出，让车顺着刚才的修正方向滑过去，
   而不是像以前那样一丢线就打死方向。 */
static int16_t s_last_turn = 0;

/* 连续帧计数：Track_Read 每调一次推进一帧（状态机里是 10ms 一次）
   看到线 5 帧、丢线 5 帧，才算数 */
static uint8_t s_on_cnt   = 0U;
static uint8_t s_lost_cnt = 0U;
static uint8_t s_side_cnt = 0U;   /* 直角：连续压线的帧数 */
static uint8_t s_side_dir = 0U;   /* 结论方向：1 左侧 / 2 右侧（多数表决出来的） */
static uint8_t s_left_n   = 0U;   /* 这段连续帧里，左侧报了几次 */
static uint8_t s_right_n  = 0U;   /* 这段连续帧里，右侧报了几次 */
static uint8_t s_on_ok    = 0U;
static uint8_t s_lost_ok  = 0U;
static uint8_t s_side_ok  = 0U;

/* 圆环入口：连续帧计数 + 多数表决出来的方向（同直角那套思路，抗抖动） */
static uint8_t s_ring_cnt = 0U;
static uint8_t s_ring_dir = 0U;   /* 1 左侧 / 2 右侧 */
static uint8_t s_ring_l_n = 0U;
static uint8_t s_ring_r_n = 0U;
static uint8_t s_ring_ok  = 0U;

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

    s_ring_cnt = 0U;
    s_ring_dir = 0U;
    s_ring_l_n = 0U;
    s_ring_r_n = 0U;
    s_ring_ok  = 0U;
}

void Track_Read(void)
{
    g_tr.s1 = (uint8_t)(HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_8)  == TR_BLACK_LEVEL);
    g_tr.s2 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == TR_BLACK_LEVEL);
    g_tr.s3 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == TR_BLACK_LEVEL);
    g_tr.s4 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == TR_BLACK_LEVEL);
    g_tr.s5 = (uint8_t)(HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == TR_BLACK_LEVEL);

    //顺手把"连续几帧"算掉，状态机直接用结论，不用自己数
    {
        uint8_t n = Track_CountBlack();

        if (n > 0U)  { if (s_on_cnt   < 255U) { s_on_cnt++;   } } else { s_on_cnt   = 0U; }
        if (n == 0U) { if (s_lost_cnt < 255U) { s_lost_cnt++; } } else { s_lost_cnt = 0U; }

        s_on_ok   = (s_on_cnt   >= 5U) ? 1U : 0U;
        s_lost_ok = (s_lost_cnt >= 5U) ? 1U : 0U;

        /* 直角：从最左(或最右)往中间数，连续压到 2 路或 3 路黑线。
           连续多少帧才算数见 track.h 的 TR_SIDE_FRAMES（按 20mm 间距算的 10 帧）。

           为什么"连续"要真的连续：线从边上滑进来时，中间会空一路，
           那种情况数不到 2，就不会误判。 */
        {
            uint8_t left_run  = 0U;   /* 最左边连续压了几路：0/1/2/3 */
            uint8_t right_run = 0U;   /* 最右边连续压了几路：0/1/2/3 */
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

            /* 最左 2 路或 3 路 = 左侧直角；最右 2 路或 3 路 = 右侧直角。
               两边同时 >=2 只可能是 5 路全压（起跑线/横线/斑马纹），
               那绝不是直角 —— 不排除的话一按 L 车就原地转起来了。 */
            if ((left_run  >= 2U) && (right_run < 2U)) { side = 1U; }   /* 左侧 */
            if ((right_run >= 2U) && (left_run  < 2U)) { side = 2U; }   /* 右侧 */

            /* 计数：连续 TR_SIDE_FRAMES 帧压到就算成立。
               方向怎么办：硬件抖动会让"左边亮几帧、右边亮几帧"交替出现，
               如果用最后一帧定方向，偶尔就会转反。所以改成多数表决 ——
               这 10 帧里左边报得多就往左，右边报得多就往右。
               只有平局才保留上一次的结论。 */
            if (side != 0U) {
                if (s_side_cnt < 255U) { s_side_cnt++; }

                if (side == 1U) { if (s_left_n  < 255U) { s_left_n++;  } }
                else            { if (s_right_n < 255U) { s_right_n++; } }

                if (s_left_n > s_right_n)      { s_side_dir = 1U; }
                else if (s_right_n > s_left_n) { s_side_dir = 2U; }
                /* 平局：s_side_dir 保持不动 */
            } else {
                s_side_cnt = 0U;
                s_left_n   = 0U;
                s_right_n  = 0U;
            }

            s_side_ok = (s_side_cnt >= TR_SIDE_FRAMES) ? 1U : 0U;
        }

        /* 圆环入口：中间(s3) + 某一侧的最外，中间隔的那一路必须是白的。
           "两边黑、中间空" 就是圆环张开的口子；五路全压时中间是黑的，
           所以选路口和三条合并点永远不会走到这里。

           ★ 左右最外不能同时亮。三条路合并那种对称图形会把
             s1 和 s5 一起点亮（中间亮不亮都可能），那时候左右两边
             都在报，但它不是圆环 —— 只要 s1、s5 同时压线就一律作废。 */
        {
            uint8_t outer_both = ((g_tr.s1 != 0U) && (g_tr.s5 != 0U)) ? 1U : 0U;
            uint8_t l = ((g_tr.s3 != 0U) && (g_tr.s1 != 0U) && (g_tr.s2 == 0U)) ? 1U : 0U;
            uint8_t r = ((g_tr.s3 != 0U) && (g_tr.s5 != 0U) && (g_tr.s4 == 0U)) ? 1U : 0U;

            if ((outer_both != 0U) || ((l != 0U) && (r != 0U))) {
                /* 左右最外同时压线 = 合并点那种对称图形，不是圆环 */
                s_ring_cnt = 0U;
                s_ring_l_n = 0U;
                s_ring_r_n = 0U;
            } else if ((l != 0U) || (r != 0U)) {
                if (s_ring_cnt < 255U) { s_ring_cnt++; }

                if (l != 0U) { if (s_ring_l_n < 255U) { s_ring_l_n++; } }
                else         { if (s_ring_r_n < 255U) { s_ring_r_n++; } }

                if (s_ring_l_n > s_ring_r_n)      { s_ring_dir = 1U; }
                else if (s_ring_r_n > s_ring_l_n) { s_ring_dir = 2U; }
            } else {
                s_ring_cnt = 0U;
                s_ring_l_n = 0U;
                s_ring_r_n = 0U;
            }

            s_ring_ok = (s_ring_cnt >= TR_RING_FRAMES) ? 1U : 0U;
        }
    }
}

float Track_Error(void)
{
    float   sum = 0.0f;
    uint8_t cnt = 0U;

    /* 5 路全部参与加权：s1~s5，权重 +2 / +1 / 0 / -1 / -2
       权重顺序按实际装法（s1 在车体右侧，s5 在车体左侧，见 track.h）。
       分辨率比只用中间三路细一倍：单路 ±1 或 ±2，相邻两路 ±0.5 或 ±1.5。 */
    if (g_tr.s1 != 0U) { sum += W_LEFT2;  cnt++; }
    if (g_tr.s2 != 0U) { sum += W_LEFT1;  cnt++; }
    if (g_tr.s3 != 0U) { sum += W_MID;    cnt++; }
    if (g_tr.s4 != 0U) { sum += W_RIGHT1; cnt++; }
    if (g_tr.s5 != 0U) { sum += W_RIGHT2; cnt++; }

    /* 一路都没看见 → 脱线。
       不清零、不报 0，保持上一次的误差，让车按原方向继续修。 */
    if (cnt == 0U)
    {
        g_tr_lost = 1U;
        return g_tr_error;
    }

    /* 五路全压（整块黑）：+2 +1 0 -1 -2 抵消成 0，车会以为"我正对线"
       然后直冲出去。只有这种"真的分不清哪边"才保持上一次的方向。 */
    if ((cnt >= 5U) && (sum > -0.01f) && (sum < 0.01f))
    {
        g_tr_lost = 0U;
        return g_tr_error;
    }

    g_tr_lost  = 0U;
    g_tr_error = sum / (float)cnt;   /* 取平均：单路 ±1~±2，相邻两路 ±0.5~±1.5 */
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
        /* 全白：保持上一次的转向量，不放大也不清零。
           以前这里给满舵（±1.0），问题是 g_tr_lost 在"第一帧没线"
           就置位了，而状态机要连续 5 帧才判成"真的断线" ——
           等于每次丢线的前 40ms 车都在打死方向，全白反而歪得更厉害。
           也不清零：清零是"直着走"，会把刚才正在做的修正趋势丢掉，
           急弯冲出去以后就再也拐不回来了。
           保持原值 = 车顺着刚才那个方向平滑滑过去。 */
        turn = (float)s_last_turn / (float)TR_TURN_MAX;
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
    s_last_turn = g_tr_turn;      /* 记住这一帧的方向，下一帧全白时原样用 */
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

/* 直角：最外侧 + 相邻同时压线，连续 3 帧。见 Track_Read 里的说明。 */
uint8_t Track_SideHit(void)
{
    return s_side_ok;
}

/* 直角往哪边转：只要 Track_SideHit() 成立，这里就有确定的值。
   +1 = 左侧触发（s1/s2 一路），-1 = 右侧触发（s4/s5 一路），0 = 还没触发。
   用它代替 error 的符号定方向 —— error 是加权值，硬件一抖符号就翻，
   而"哪一侧连续 10 帧压着线"是几何事实，不会抖。 */
int8_t Track_SideDir(void)
{
    if (s_side_ok == 0U) {
        return 0;
    }
    return (s_side_dir == 1U) ? (+1) : (-1);
}

/* 圆环入口：中间 + 最外同时压线、中间隔的那路是白的，连续 5 帧 */
uint8_t Track_RingSeen(void)
{
    return s_ring_ok;
}

/* 环比在哪边：+1 = s1 那侧（车体右侧）/ -1 = s5 那侧（车体左侧）/ 0 未定 */
int8_t Track_RingDir(void)
{
    if (s_ring_ok == 0U) {
        return 0;
    }
    return (s_ring_dir == 1U) ? (+1) : (-1);
}

/* 连续 5 帧看到线 */
uint8_t Track_OnLineSeen(void)
{
    return s_on_ok;
}

/* 连续 5 帧全白 */
uint8_t Track_LostSeen(void)
{
    return s_lost_ok;
}