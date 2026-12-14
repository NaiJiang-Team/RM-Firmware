//
// Created by 29491 on 2026/11/17.
//
#include "beep.h"
#include "music.h"
TIM_HandleTypeDef htim7;          /* 原来是 extern，车上没人定义，必须自己定义 */

static uint16_t beep_arr = 0;

void BEEP_Toggle(void)
{
    HAL_GPIO_TogglePin(BEEP_PORT, BEEP_PIN);
}

void TIM7_IRQHandler(void)
{
    HAL_TIM_IRQHandler(&htim7);
}

void BEEP_Init(void)
{
    __HAL_RCC_TIM7_CLK_ENABLE();

    htim7.Instance               = TIM7;
    htim7.Init.Prescaler         = 72U - 1U;   /* 72MHz -> 1MHz */
    htim7.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim7.Init.Period            = 999U;
    htim7.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

    (void)HAL_TIM_Base_Init(&htim7);

    HAL_NVIC_SetPriority(TIM7_IRQn, 6U, 0U);
    HAL_NVIC_EnableIRQ(TIM7_IRQn);

    HAL_GPIO_WritePin(BEEP_PORT, BEEP_PIN, GPIO_PIN_SET);
    BEEP_Stop();
}

// freq=0静音，freq>0设置音调
void BEEP_SetFreq(uint16_t freq)
{
    BEEP_Stop();
    if(freq == 0)
    {
        return;
    }
    // 72M / (71+1) = 1MHz定时器时钟
    // 半个周期进一次中断翻转IO
    beep_arr = (uint16_t)(1000000U / (2U * freq));
    __HAL_TIM_SET_AUTORELOAD(&htim7, beep_arr - 1);
    __HAL_TIM_SET_COUNTER(&htim7, 0);
    HAL_TIM_Base_Start_IT(&htim7);
}

void BEEP_Stop(void)
{
    HAL_TIM_Base_Stop_IT(&htim7);
    HAL_GPIO_WritePin(BEEP_PORT, BEEP_PIN, GPIO_PIN_SET);
}

/* ============================================================
 * 滑音专用：只改重装值，不停定时器
 *
 * BEEP_SetFreq() 每次都会 BEEP_Stop() 再重新启动，那是给
 * "一个音符一个音符"用的。滑音要每 40ms 改一次频率，如果每次
 * 都停一下，波形会断、听着发毛。
 *
 * 这里只做两件事：
 *   1. 改 ARR（自动重装值）—— 决定下次翻转间隔
 *   2. 清 CNT（计数器）—— 让新频率立刻生效
 *
 * 为什么必须清 CNT：如果新的 ARR 比当前计数值还小，硬件要等
 * CNT 数到 65535 溢出才重装，那就静音 65ms 了，会听到"咔"。
 * ============================================================ */
static void BEEP_Shift(uint16_t freq)
{
    if(freq == 0)
    {
        return;
    }
    beep_arr = (uint16_t)(1000000U / (2U * freq));
    __HAL_TIM_SET_AUTORELOAD(&htim7, beep_arr - 1);   /* 先改 ARR */
    __HAL_TIM_SET_COUNTER(&htim7, 0);                 /* 再清零，立刻按新频率走 */
}

/* ============================================================
 * 三种警笛音效
 *
 * 都靠同一路 PC9 输出，区别只在"频率怎么变"：
 *
 *   消防车  Wail  —— 频率在 600~1500Hz 之间缓慢上下来回滑
 *                    一个来回约 4.2 秒，听感是长长的"呜——"
 *
 *   警车    Hi-Lo —— 两个固定频率 950 / 700Hz 每 400ms 硬切
 *                    听感是慢速的"嘀——嘟——嘀——嘟"
 *
 *   救护车  Hi-Lo —— 同样两个音，但更高（1150 / 780Hz）、
 *                    更快（每 200ms），听感是"嘀嘟嘀嘟嘀嘟"
 *
 * 三个音效加起来约 29 秒，主循环无限重复。
 * ============================================================ */

#define WAIL_LO        600      /* 消防车最低频率 Hz（不加 U，要跟 int32_t 比大小） */
#define WAIL_HI       1500      /* 消防车最高频率 Hz */
#define WAIL_DELTA      17      /* 每步变化多少 Hz（越小滑得越慢） */
#define WAIL_STEP_MS    40U     /* 每步持续多少 ms */
#define WAIL_ROUNDS      2U     /* 几个来回 */

#define POLICE_HI      950U     /* 警车高音 Hz */
#define POLICE_LO      700U     /* 警车低音 Hz */
#define POLICE_MS      400U     /* 每个音持续 ms */
#define POLICE_TIMES    12U     /* 交替几次（一次 = 高+低） */

#define AMB_HI        1150U     /* 救护车高音 Hz */
#define AMB_LO         780U     /* 救护车低音 Hz */
#define AMB_MS         200U     /* 每个音持续 ms */
#define AMB_TIMES       20U     /* 交替几次 */

/* ---------- 消防车：呜——呜—— 缓慢滑音 ---------- */
void Play_FireTruck(void)
{
    uint16_t round;
    int32_t f;              /* 用有符号：下降循环减到负数也能正确退出，
                               用 uint32_t 会下溢成 40 亿，循环停不下来 */

    /* 必须先启动一次定时器：BEEP_Shift() 只改频率不停/不启定时器，
       第一次不启动的话整段滑音都是静音 */
    BEEP_SetFreq(WAIL_LO);

    for(round = 0U; round < WAIL_ROUNDS; round++)
    {
        /* 上升：600 → 1500，约 2.1 秒 */
        for(f = WAIL_LO; f <= WAIL_HI; f += WAIL_DELTA)
        {
            BEEP_Shift((uint16_t)f);
            if (Music_Delay(WAIL_STEP_MS) == 0U) { return; }
        }

        /* 下降：1500 → 600，约 2.1 秒 */
        for(f = WAIL_HI; f >= WAIL_LO; f -= WAIL_DELTA)
        {
            BEEP_Shift((uint16_t)f);
            if (Music_Delay(WAIL_STEP_MS) == 0U) { return; }
        }
    }

    BEEP_Stop();
}

/* ---------- 警车：嘀——嘟—— 慢速双音 ---------- */
void Play_Police(void)
{
    uint16_t i;

    for(i = 0U; i < POLICE_TIMES; i++)
    {
        BEEP_SetFreq(POLICE_HI);
        if (Music_Delay(POLICE_MS) == 0U) { return; }

        BEEP_SetFreq(POLICE_LO);
        if (Music_Delay(POLICE_MS) == 0U) { return; }
    }

    BEEP_Stop();
}

/* ---------- 救护车：嘀嘟嘀嘟 快速双音 ---------- */
void Play_Ambulance(void)
{
    uint16_t i;

    for(i = 0U; i < AMB_TIMES; i++)
    {
        BEEP_SetFreq(AMB_HI);
        if (Music_Delay(AMB_MS) == 0U) { return; }

        BEEP_SetFreq(AMB_LO);
        if (Music_Delay(AMB_MS) == 0U) { return; }
    }

    BEEP_Stop();
}

/* ---------- 轮流放：消防车 → 警车 → 救护车 ---------- */
void Play_SirenDemo(void)
{
    Play_FireTruck();       /* 约 4.2 秒 ×2 个来回 ≈ 8.5 秒 */
    if (Music_Delay(800U) == 0U) { return; }

    Play_Police();          /* 12 × 0.8 秒 ≈ 9.6 秒 */
    if (Music_Delay(800U) == 0U) { return; }

    Play_Ambulance();       /* 20 × 0.4 秒 = 8 秒 */
    if (Music_Delay(1500U) == 0U) { return; }
}

#define E8   227U    /* 八分音符 */
#define E8D  340U    /* 附点八分 */
#define E16  114U    /* 十六分 */
#define E4   454U    /* 四分音符 */
#define E4D  681U    /* 附点四分 */

const Note_t MoChouXiang[] =
{
    /* 我被困在了这片混沌 柳暗花明一村一村一村一村又一村 */
    {M6,E8},{M5,E8},{M3,E8},{M5,E8},{M5,E8},{M6,E8},
    {M5,E8},{M5,E8},{M3,E8},{M3,E8},{M3,E8},{M3,E8},
    {M2,E8},{M3,E8},{M5,E8},{M3,E8},{M2,E8},{M3,E8},
    {M5,E8},{M3,E8},{M2,E8},{M3,E8},{M3,E8},{L7,E8},
    {M3,E8},{M1,E8},{M2,E8},{M3,E8},{M2,E8},{M3,E8},
    {M3,E8},{M2,E8},{M3,E8},{M2,E8},{M5,E8D},{M3,E16},
    {M3,E8},{M3,E8},{M3,E8},{M2,E8},{M2,E8},{M2,E8},
    {M2,E8},{M2,E8},

    /* 不能理顺我自己的疑问 病榻上传来了我微弱的呼吸声 */
    {M1,E8},{M3,E8},{M1,E8},{M3,E8},{M5,E8},{M5,E8},
    {M5,E8},{M3,E8},{M2,E8},{M3,E8},{M5,E8},{M3,E8},
    {M3,E8},{M3,E8},{M2,E8},{M3,E8},{M5,E8},{M3,E8},
    {M1,E8},{REST,E8},{REST,E8},{M5,E8},{M5,E8},{M3,E8},
    {M2,E8},{M3,E8},{M5,E8},{M3,E8},{M2,E8},{M3,E8},
    {M2,E8},{M3,E8},{M5,E8},{M3,E8},{M2,E8},{REST,E8},
    {M5,E8},{M5,E8},{M6,E8},{M3,E8},{M5,E8},{M1,E8},
    {M1,E8},{M1,E8},{M1,E8},{M1,E8},{M5,E8},{M5,E8},
    {M3,E8},

    /* 没有啥大能耐也无法忍受失败 杀死人的从来不是挫折而是期待 */
    {M2,E8},{REST,E8},{M3,E8},{M2,E8},{M3,E8},{M2,E8},
    {M3,E8},{M2,E8},{M2,E8},{M2,E8},{M2,E8},{M3,E8},
    {M3,E8},{M3,E8},{M3,E8},{M2,E8},{M1,E8},{M5,E8},
    {M5,E8},{M3,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},
    {M6,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},
    {M3,E8},{M5,E8},{M3,E8},{M5,E8},{M6,E8},{M5,E8},
    {M5,E8},{M5,E8},{M5,E8},{M5,E8},{M3,E8},{M5,E8},
    {M5,E8},{M3,E8},{M3,E8},

    /* 遏制住我发疯也没有让我太痛快 哦我茅塞顿开原来是自尊心在作怪 */
    {M2,E8},{M2,E8},{M2,E8},{M2,E8},{M2,E8},{M1,E8},
    {M1,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},
    {M2,E8},{M2,E8},{M2,E8},{M2,E8},{M2,E8},{M1,E8},
    {M1,E8},{M5,E8},{M5,E8},{M3,E8},{M5,E8},{M1,E8},
    {REST,E8},{M5,E8},{M3,E8},{M3,E8},{M3,E8},{M2,E8},
    {M1,E8},{M1,E8},{M1,E8},{M5,E8},{M3,E8},{M3,E8},
    {M2,E8},{M3,E8},{M2,E8},{M2,E8},{M2,E8},{M2,E8},
    {M2,E8},{M3,E8},{M2,E8},{M2,E8},{M2,E8},{M3,E8},
    {M2,E8},

    /* 漏了一拍我只能每天都把自己搞得很晕 坏事降临头上也不清醒啦 */
    {M5,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},
    {M6,E8},{M3,E8},{M5,E8},{M6,E8},{M5,E8},{M5,E8},
    {M5,E8},{M3,E8},{M3,E8},{M3,E8},{M5,E8},{M5,E8},
    {M5,E8},{M6,E8},{M5,E8},{M5,E8},{M3,E8},{M3,E8},
    {M5,E8},{M5,E8},{M6,E8},{M5,E8},{M5,E8},{M3,E8},
    {M3,E8},{M5,E8},{M5,E8},{M1,E8},{M1,E8},{M1,E8},
    {M1,E8},{M5,E8},{M3,E8},{M3,E8},{M3,E8},{M2,E8},
    {M1,E4D},{M5,E8},{M3,E8},{M3,E8},{M3,E8},{M2,E8},

    /* 可笼罩在我头顶上的乌云 紧跟着我逃不出她的手心 */
    {M1,E8},{REST,E8},{M5,E8},{M3,E8},{M3,E8},{M3,E8},
    {M1,E8},{M1,E8},{M3,E8},{M2,E8},{M3,E8},{M2,E8},
    {M1,E8},{M1,E8},{M1,E8},{M3,E8},{M2,E8},{M3,E8},
    {M2,E8D},{M1,E16},{M6,E8},{M5,E8},{M5,E8},{M3,E8},
    {M3,E8},{M5,E8},{M5,E8},{M5,E8},{M6,E8},{M5,E8},
    {M5,E8},{M3,E8},{M3,E8},{M5,E8},{M5,E8},{M6,E8},
    {M5,E8},{M5,E8},{M3,E8},{M5,E8},{M3,E8},{M1,E8},
    {M1,E8},

    /* 我的愁绪千丝万缕挥之不去 闭上眼眼眶里下了场雨 */
    {M1,E8},{M1,E8},{M1,E8},{M5,E8},{M3,E8},{M3,E8},
    {M3,E8},{M2,E8},{M1,E8},{M1,E8},{M1,E8},{M5,E8},
    {M3,E8},{M3,E8},{M3,E8},{M2,E8},{M1,E8},{M1,E8},
    {M1,E8},{M5,E8},{M3,E8},{M3,E8},{M2,E8},{M3,E8},
    {M3,E8},{M2,E8},{M3,E8},{M2,E8},{M1,E8},{M1,E8},
    {M3,E8},{M2,E8},{M3,E8},{M2,E8},{M1,E8},{M1,E8},
    {M5,E8},{REST,E8},{M3,E8},{M3,E8},{M2,E8},{M3,E8},
    {M2,E8},{M3,E8},{M3,E8},{M2,E8},{M1,E8},{M5,E8},
    {M3,E8},{M3,E8},

    /* 坠入梦乡也弄湿了枕巾 梦把我拽到个好地方摇摇晃晃到莫愁乡 */
    {M5,E8},{M5,E8},{M6,E8},{M3,E8},{M3,E8},{M5,E8},
    {M5,E8},{M3,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},
    {M3,E8},{M5,E8},{M3,E8},{M1,E8},{M1,E8},{M3,E8},
    {M3,E8},{M2,E8},{M3,E8},{M1,E8},{M1,E8},{M1,E8},
    {M1,E8},{M3,E8},{M3,E8},{M2,E8},{M3,E8},{M2,E8},
    {M3,E8},{M2,E8},{M2,E8},{M1,E8},{M2,E8},{REST,E8},
    {M2,E8},{M2,E8},{M1,E8},{M2,E8},{M3,E8},{M2,E8},
    {M3,E8},{M1,E8},

    /* 炊烟漫过青砖黛瓦 脚印伴随着微光 这伤不痛不痒 */
    {M6,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},{M5,E8},
    {M3,E8},{M5,E8},{M3,E8},{M5,E8},{M6,E8},{M5,E8},
    {M5,E8},{M5,E8},{M5,E8},{M5,E8},{M3,E8},{M5,E8},
    {M3,E8},{M5,E8},{M1,E8},{M1,E8},{M1,E8},{M1,E8},
    {M1,E8},{M5,E8},{M5,E8},{M3,E8},{M3,E8},{M3,E8},
    {M2,E8},{M3,E8},{M1,E8},{M1,E8},{M1,E8},{M5,E8},
    {M2,E8},{M3,E8},{M2,E8},{M3,E8},{M6,E8},{M5,E8},
    {M5,E8},{M5,E8},{M5,E8},{M5,E8},{M3,E8},{M5,E8},
    {M3,E8},{M5,E8},

    /* 她讲你在说谎 都是装的坚强 你眼里带着泪光 */
    {M1,E8},{M1,E8},{M1,E8},{M3,E8},{M3,E8},{M3,E8},
    {M3,E8},{M2,E8},{M3,E8},{M2,E8},{M2,E8},{M2,E8},
    {M2,E8},{M2,E8},{M2,E8},{M2,E8},{M3,E8},{M3,E8},
    {M3,E8},{M2,E8},{M2,E8},{M2,E8},{M2,E8},{M2,E8},
    {M1,E8},{M1,E8},{M3,E8},{M3,E8},{M1,E8},{M6,E8},
    {M5,E8},{M5,E8},{M3,E8},{M3,E8},{M5,E8},{M5,E8},
    {M5,E8},{M6,E8},{M5,E8},{M5,E8},{M3,E8},{M3,E8},
    {M5,E8},{M5,E8},

    /* 我诉愁肠向莫愁乡 把叹息吹成地上霜 明明快崩溃了却还要乔装无关痛痒 */
    {M6,E8},{M5,E8},{M5,E8},{M3,E8},{M3,E8},{M3,E8},
    {M1,E8},{M3,E8},{M1,E8},{M1,E8},{M1,E8},{M5,E8},
    {M5,E8},{M3,E8},{M2,E8},{M3,E8},{M1,E8},{M1,E8},
    {M1,E8},{M5,E8},{M5,E8},{M3,E8},{M2,E8},{M3,E8},
    {M1,E8},{M1,E8},{M1,E8},{M5,E8},{M5,E8},{M3,E8},
    {M2,E8},{M3,E8},{M3,E8},{M2,E8},{M2,E8},{M3,E8},
    {M2,E8},{M3,E8},{M2,E8},{M3,E8},{M2,E8},{M3,E8},
    {M2,E8},{M1,E8},

    /* 墙边拨浪鼓叮当响 往我手心上放块儿糖 娃儿莫慌姥姥在你边上 */
    {M6,E8},{M5,E8},{M5,E8},{M3,E8},{M3,E8},{M5,E8},
    {M5,E8},{M5,E8},{M6,E8},{M5,E8},{M5,E8},{M3,E8},
    {M3,E8},{M5,E8},{M5,E8},{M6,E8},{M5,E8},{M5,E8},
    {M3,E8},{M3,E8},{M2,E8},{M3,E8},{M1,E8},{M1,E8},
    {M1,E8},{M1,E8},{M5,E8},{M5,E8},{M3,E8},{M2,E8},
    {M3,E8},{M1,E8},{REST,E8},{M5,E8},{M5,E8},{M3,E8},
    {M2,E8},{M3,E8},{M1,E8},{REST,E8},{M5,E8},{M5,E8},
    {M3,E8},{M2,E8},{M3,E8},

    /* 放声大哭吧这里没人会笑话你 人生大事莫过生死其他都不要紧 */
    {M3,E8},{M2,E8},{M2,E8},{M3,E8},{M3,E8},{M2,E8D},
    {M1,E16},{M3,E8},{M2,E8},{M3,E8},{M2,E8},{M1,E8},

};


uint16_t MoChouXiang_Cnt = sizeof(MoChouXiang)/sizeof(Note_t);

/* ============================================================
 * 播放速度倍率
 *
 *   100 = 原速 132bpm（每个八分音符 227ms）      听着像加速念字
 *   150 = 慢 50%（每个八分 341ms）3 分 14 秒
 *   180 = 慢 80%（每个八分 409ms）3 分 52 秒
 *   200 = 慢一倍（每个八分 454ms）4 分 18 秒    你说太慢
 *   175 = 慢 75%（每个八分 397ms）3 分 46 秒    ← 当前
 *
 * 数值越大越慢。改这一行就行，数组里的时值不用重新生成。
 * 用 uint32_t 中转：681 × 200 = 136200，超过 uint16_t 上限 65535
 * ============================================================ */
#define MOCHOU_SPEED   175U

void Play_MoChouXiang(void)
{
    uint16_t i;

    for(i = 0U; i < MoChouXiang_Cnt; i++)
    {
        /* 先把时值按倍率放大，再算发声时长
           用 uint32_t 中转：681 × 160 = 108960，超过 uint16_t 上限 65535 */
        uint16_t dur = (uint16_t)(((uint32_t)MoChouXiang[i].time * MOCHOU_SPEED) / 100U);

        BEEP_SetFreq(MoChouXiang[i].tone);

        
        {
            uint16_t hold = (dur > 15U) ? (uint16_t)(dur - 15U) : dur;
            if (Music_Delay(hold) == 0U) { return; }
        }

        BEEP_Stop();
        if (Music_Delay(15U) == 0U) { return; }
    }
}
