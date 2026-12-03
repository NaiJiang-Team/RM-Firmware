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

/* ---------------- 圆环：六段时序识别器 ----------------
   不是判"某一帧长什么样"，是判"这几帧按顺序出没出现"。
   因为入口的张力和出口的张开图案完全一样，只有中间经历过
   合拢→单线这个过程，才能证明脚下这个是圆环。 */
static uint8_t s_ring_st   = 0U;   /* 0 IDLE / 1 SIDE / 2 MERGE / 3 SOLID / 4 BACK */
static uint8_t s_ring_side = 0U;   /* 张开在 s1 侧 = 1，在 s5 侧 = 2 */
static uint8_t s_ring_c    = 0U;   /* 当前这一段连续成立了几帧 */
static uint8_t s_ring_to   = 0U;   /* 当前这一段已经等了多少帧（超时就作废） */
static uint8_t s_ring_in   = 0U;   /* 已经在环里了：再看到张开就是出口 */
static uint8_t s_ring_ev   = 0U;   /* 待取事件：0 无 / 1 刚进环 / 2 刚出环 */
static uint8_t s_ring_cool = 0U;   /* 进环后的冷却期：拐弯时图案会乱，先别判出口 */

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

        /* ==================== 圆环：六段时序识别 ====================
           ① 主道      s3
           ② 弧线出现  s3 + 一侧最外，中间隔的那路是白的
           ③ 靠拢     同侧三路连成一片
           ④ 合拢     只剩中间 + 相邻一路（★ 两路，不是五路全压）
           ⑤ 回到中间 只剩 s3 一路
           ⑥ 再次张开 图案和 ② 完全一样 → 这一刻才确认是圆环

           为什么非要走完这六段：② 和 ⑥ 的图案一模一样，单看任何
           一帧都分不出"刚靠近"还是"绕完一圈回到出口"。只有中间
           经历过 ③④⑤ 这个过程，才能证明脚下这个是圆环而不是别的东西。

           为什么正弦波不会误触发：② 要求 s1 亮、s2 白、s3 亮。一条
           连续的斜线不可能同时压到 s1 和 s3 却漏掉中间的 s2 —— 只有
           圆环张开的两条线才会这样。

           任何一段断开超过超时帧数，整串作废回 IDLE，绝不跨段硬凑。 */
        {
            /* ② / ⑥ */
            uint8_t a2 = ((g_tr.s3 != 0U) && (g_tr.s1 != 0U) && (g_tr.s2 == 0U)) ? 1U : 0U;
            uint8_t b2 = ((g_tr.s3 != 0U) && (g_tr.s5 != 0U) && (g_tr.s4 == 0U)) ? 1U : 0U;

            /* ③ 同侧三路连片 */
            uint8_t a3 = ((g_tr.s1 != 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U)) ? 1U : 0U;
            uint8_t b3 = ((g_tr.s5 != 0U) && (g_tr.s4 != 0U) && (g_tr.s3 != 0U)) ? 1U : 0U;

            /* ④ 最外灭了，只剩中间 + 相邻一路 */
            uint8_t a4 = ((g_tr.s1 == 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U)) ? 1U : 0U;
            uint8_t b4 = ((g_tr.s5 == 0U) && (g_tr.s4 != 0U) && (g_tr.s3 != 0U)) ? 1U : 0U;

            /* ⑤ 只剩 s3 一路 */
            uint8_t mid1 = ((n == 1U) && (g_tr.s3 != 0U)) ? 1U : 0U;

            switch (s_ring_st) {

            case 0U:   /* IDLE：等弧线出现 */
                /* 刚判完进环那一小段：车正在往里拐，图案会乱出各种形状，
                   这时候绝不能判出口 —— 冷却期只倒计时，不判任何东西。 */
                if (s_ring_cool > 0U) {
                    s_ring_cool--;
                    s_ring_c = 0U;
                    break;
                }

                if ((a2 != 0U) || (b2 != 0U)) {
                    if (s_ring_in != 0U) {
                        /* 已经在环里，又看到张开 = 绕回出口了 */
                        if (s_ring_c < 255U) { s_ring_c++; }
                        if (s_ring_c >= 5U) {
                            s_ring_c  = 0U;
                            s_ring_in = 0U;
                            s_ring_ev = 2U;          /* 出环 */
                            s_ring_st = 5U;          /* 锁住：等张开特征散掉再重新开始 */
                            s_ring_to = 0U;
                        }
                    } else {
                        s_ring_side = (a2 != 0U) ? 1U : 2U;
                        s_ring_st   = 1U;
                        s_ring_c    = 1U;
                        s_ring_to   = 0U;
                    }
                } else {
                    s_ring_c = 0U;
                }
                break;

            case 1U:   /* SIDE：等它靠拢成三路连片 */
                if (((s_ring_side == 1U) && (a3 != 0U)) ||
                    ((s_ring_side == 2U) && (b3 != 0U))) {
                    if (s_ring_c < 255U) { s_ring_c++; }
                    if (s_ring_c >= 2U) {
                        s_ring_st = 2U;  s_ring_c = 0U;  s_ring_to = 0U;
                    }
                } else {
                    s_ring_c = 0U;
                    if (s_ring_to < 255U) { s_ring_to++; }
                    if (s_ring_to > TR_RING_T_SIDE) { s_ring_st = 0U; s_ring_to = 0U; }
                }
                break;

            case 2U:   /* MERGE：等合拢（只剩中间 + 相邻一路） */
                if (((s_ring_side == 1U) && (a4 != 0U)) ||
                    ((s_ring_side == 2U) && (b4 != 0U))) {
                    if (s_ring_c < 255U) { s_ring_c++; }
                    if (s_ring_c >= 2U) {
                        s_ring_st = 3U;  s_ring_c = 0U;  s_ring_to = 0U;
                    }
                } else {
                    s_ring_c = 0U;
                    if (s_ring_to < 255U) { s_ring_to++; }
                    if (s_ring_to > TR_RING_T_MERGE) { s_ring_st = 0U; s_ring_to = 0U; }
                }
                break;

            case 3U:   /* SOLID：等合拢散开、回到中间单线 */
                if (mid1 != 0U) {
                    if (s_ring_c < 255U) { s_ring_c++; }
                    if (s_ring_c >= 2U) {
                        s_ring_st = 4U;  s_ring_c = 0U;  s_ring_to = 0U;
                    }
                } else {
                    s_ring_c = 0U;
                    if (s_ring_to < 255U) { s_ring_to++; }
                    if (s_ring_to > TR_RING_T_SOLID) { s_ring_st = 0U; s_ring_to = 0U; }
                }
                break;

            case 4U:   /* BACK：同一侧再次张开 → 确认是圆环，报进环事件 */
                if (((s_ring_side == 1U) && (a2 != 0U)) ||
                    ((s_ring_side == 2U) && (b2 != 0U))) {
                    if (s_ring_c < 255U) { s_ring_c++; }
                    if (s_ring_c >= 3U) {
                        s_ring_st = 0U;  s_ring_c = 0U;  s_ring_to = 0U;
                        s_ring_in = 1U;              /* 从现在起算"在环里" */
                        s_ring_ev = 1U;              /* 进环 */
                        s_ring_cool = TR_RING_COOL;  /* 拐弯期间别判出口 */
                    }
                } else {
                    s_ring_c = 0U;
                    if (s_ring_to < 255U) { s_ring_to++; }
                    if (s_ring_to > TR_RING_T_BACK) { s_ring_st = 0U; s_ring_to = 0U; }
                }
                break;

            case 5U:   /* LOCK：刚出环，张开特征还没散，先别重新判 */
                if (mid1 != 0U) {
                    s_ring_st = 0U;
                    s_ring_c  = 0U;
                    s_ring_to = 0U;
                } else {
                    if (s_ring_to < 255U) { s_ring_to++; }
                    if (s_ring_to > TR_RING_T_LOCK) { s_ring_st = 0U; s_ring_to = 0U; }
                }
                break;

            default:
                s_ring_st = 0U;
                break;
            }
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

/* 圆环事件：读完自动清零，所以状态机里只写一次 if 就行，不会重复触发。
   0 = 没有  1 = 刚判定进环  2 = 刚判定出环 */
uint8_t Track_RingEvent(void)
{
    uint8_t e = s_ring_ev;
    s_ring_ev = 0U;
    return e;
}

/* 环在哪一侧：+1 = s1 那侧 / -1 = s5 那侧 / 0 还没判定
   ★ 这个是传感器判出来的，不要乘 MIR()，场地镜像后它自己会跟着变 */
int8_t Track_RingSide(void)
{
    if (s_ring_side == 1U) { return (+1); }
    if (s_ring_side == 2U) { return (-1); }
    return 0;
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