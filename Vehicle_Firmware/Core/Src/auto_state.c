#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "main.h"
#include "vision_rx.h"

#define FIELD_SIDE_RIGHT   1        /* 1 = 车摆场地右侧（现在）。改这个，选路 1/3 的方向和汇合点 3 号的方向会整体翻过来 */
#define MIRROR_DIR         ((FIELD_SIDE_RIGHT != 0) ? (-1) : (+1))
#define MIR(d)             ((d) * MIRROR_DIR)             //我弄得镜像开关，会改变选路的旋转方向，都在这里判断


#define BASE_SPEED        120 //循迹基础速度

#define LOOP_SPEED           100 //环内循迹速度


//5 路全压连续这么多帧，才算真的到了选路的横线口
#define SELECT_ALL_FRAMES  3U

#define SELECT_EXTRA_FRAMES 60U


#define START_MAX_MS      3000U   /* 起步直行找线，3 秒还没压到线就往下走 */
#define TOTAL_MAX_MS      60000U  /* 规则：60 秒总超时，到点强制停 */

/* 发车后原地等视觉号码：最多等这么久，等不到就先走（路上识别到再用） */
#define VISION_WAIT_MAX_MS  5000U
/* 实在没有号码时走哪条：2 = 中间路线 */
#define ROUTE_DEFAULT       2U


#define CORNER_ALIGN_FRAMES  60U

/* 全白之后还要再往前送多少帧 */
#define CORNER_EXTRA_FRAMES  35U

/* 原地自旋（两边轮子反着转）开始之前，先静止多久。
   300ms 足够让轮子从"正转"停下来、车体惯性泄掉；改小了起不到作用，
   改大了白白吃掉 60 秒预算（一次自旋多等 0.3s，三处就是 0.9s）。 */
#define SPIN_STOP_MS         300U

/* ================ 以下都是"圆环"相关，别的地方不用 ================ */
#define JCT_QUIET_FRAMES     30U
#define JCT_FRAMES           2U
#define JCT_EXIT_FRAMES      3U
#define JCT_T_MS_1           13300U
#define JCT_T_MS_2           20500U
#define JCT_T_MS_3           13400U

/* 圆环：往里拐 / 往外切 的偏转量（±1000 是满舵） */
#define RING_TURN            800
/* 圆环：往里拐之后，等"两边最外都灭 + 中间有线"连续多少帧才算进了环道 */
#define RING_ENTER_FRAMES    3U
/* 圆环方向符号：只影响"往里拐/往外切"的正负，跟场地无关 */
#define RING_DIR_SIGN        (+1)

/* 第 2 个给定时间（从车起步算，按路线号）。
   ★ 现在圆环不走了，这三个数的含义变了：
     到点 → 解开"直角自转禁用"，同时开始允许判终点（五路全压停车）。
     以前是"进环时刻"，现在当"解禁时刻"用，数值沿用你实测的那三个。
     想提前/推后解禁，只改这三个数。 */
#define RING_T_MS_1          18280U   /* 1 号：解禁时刻 */
#define RING_T_MS_2          25280U   /* 2 号：解禁时刻（实测） */
#define RING_T_MS_3          17280U   /* 3 号：解禁时刻 */

/* 时间触发进环时用哪个方向：+1 = 往 s1 那侧（车体右），-1 = 往 s5 那侧。
   转反了就改这一个符号。 */
#define RING_DIR_FIXED       (+1)

/* 绕环阶段最多绕多久（帧，10ms 一帧）。正常情况下靠 Track_RingEvent()==2 出环，
   这个只是兜底：万一事件一直不来，到点也强行切出环，免得车在环里转圈到 60 秒。 */
#define RING_LOOP_MAX_FRAMES 600U     /* 6s */

/* 进环/出环"往里拐"至少要打舵多少帧。
   ★ 为什么需要：RING_ENTER_FRAMES 只要求 3 帧"两边最外灭 + 中间有线"，
     可环口那一段本来就是单线 —— 车到环入口时这个条件可能一进来就成立，
     于是打舵 30ms 就跳去"绕环"，等于没往里拐，车顺着主线走掉。
     400ms 是"够斜着切进环道"的最小量，环大的话可以加到 600~800。 */
#define RING_ENTER_MIN_FRAMES 40U

/* 圆环出环之后才允许判"终点五路全压停车" */
#define GOAL_FRAMES          5U

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint32_t    s_run_ms    = 0U;
static uint8_t     s_seen_line    = 0U;   /* 已经见过线 */
static int8_t      s_spin_dir  = 0;       /* 直角往哪边转：+1 / -1，触发那一刻定下来 */
static uint16_t    s_corner_ph = 0U;      /* 直角两步各自走到第几帧 */
static uint16_t    s_align_at  = 0U;      /* 走到全白时是第几帧，用来算"再送多远" */
static uint8_t     s_mid_cnt   = 0U;      /* 转的时候，中间三路连续看到线的帧数 */
static uint8_t     s_all_cnt   = 0U;      /* 选路：5 路全压连续帧数（到数后锁住不再清） */
static uint8_t     s_sel_extra = 0U;      /* 选路：确认压线后已经往前送了几帧 */
static uint8_t     s_turn_clear = 0U;     /* 转的时候已经离开"原来那条线"了 */

/* 锁存的路线号：0 = 还没定。定了就不再变，视觉后面发什么都不影响。 */
static uint8_t     s_route_fix = 0U;

/* ---- 汇合点：整条线上只有一处，车只经过它一次，判完就不再判 ---- */
static uint8_t     s_jct       = 0U;      /* 0 还没处理 / 1 已处理 */
static uint16_t    s_quiet     = 0U;      /* 连续"窄线"帧数 */
static uint8_t     s_jct_cnt   = 0U;      /* 多线连续帧数 */
static uint8_t     s_thru      = 0U;      /* 正在直行穿过汇合点 */

/* ---- 到点禁用"探头触发的直角自转"，出圆环才解禁 ---- */
static uint8_t     s_no_spin   = 0U;      /* 1 = 已过本条路线的实测用时，直角自转禁用 */

/* ---- 圆环 ---- */
static int8_t      s_ring_dir  = 0;       /* 环在哪一侧：+1 / -1 */
static uint8_t     s_loop_ph   = 0U;      /* 1 往里拐 / 2 绕环 / 3 往外切 */
static uint16_t    s_loop_cnt  = 0U;      /* 在"往里拐"这一段打舵打了几帧 */
static uint8_t     s_goal_ok   = 0U;      /* 过了第 2 个给定时间，之后五路全压才是终点 */
static uint8_t     s_goal_cnt  = 0U;      /* 终点五路全压连续帧数 */



static void Enter(AutoState_t naijiang)
{
    s_state    = naijiang;
    s_state_ms = HAL_GetTick();  //时间戳
    s_seen_line    = 0U;
    s_corner_ph    = 0U;
    s_align_at     = 0U;
    s_mid_cnt      = 0U;
    s_all_cnt      = 0U;
    s_sel_extra    = 0U;
    s_turn_clear   = 0U;


    s_quiet        = 0U;
    s_jct_cnt      = 0U;
    s_thru         = 0U;
    s_loop_ph      = 0U;
    s_loop_cnt     = 0U;
    s_goal_cnt     = 0U;
}
static uint32_t Elapsed(void)
{
    return HAL_GetTick() - s_state_ms;
}

#define ROUTE_MANUAL   2U

static uint8_t Route_Source(void)
{
    return (ROUTE_MANUAL != 0U) ? ROUTE_MANUAL : Vision_GetRoute();
}

static uint8_t Route_Ready(void)
{
    return (ROUTE_MANUAL != 0U) ? 1U : Vision_RouteReady();
}

static uint8_t Route_Fixed(void)
{
    if (s_route_fix == 0U) {
        uint8_t r = Route_Source();
        if (r != 0U) {
            s_route_fix = r;
        }
    }
    return (s_route_fix != 0U) ? s_route_fix : ROUTE_DEFAULT;
}

static void Drive(int16_t base, int16_t turn)
{
    if ((s_state == AUTO_TRACE1) && (s_seen_line != 0U) &&
        (s_no_spin == 0U) && (Track_SideHit() != 0U)) {
        /* 触发：把方向定下来，然后进直角三步的第一步 */
        s_spin_dir = (turn > 0) ? (+1) : (-1);
        Chassis_EStop();
        Enter(AUTO_CORNER_ALIGN);
        return;
    }
    {
        int16_t at = (turn < 0) ? (int16_t)(-turn) : turn;
        int16_t b  = (int16_t)((int32_t)base * (1000 - (at * 3) / 5) / 1000);

        Chassis_Drive((int16_t)(b * -1), turn);
    }
}

/* ==================== 对外接口 ==================== */

void Auto_Start(void)
{
    Chassis_EStop();
    Track_Init();
    Vision_Init();

    s_start_ms = HAL_GetTick();
    s_run_ms   =0U;
    /* 这两个只能在发车时清，不能放 Enter（要跨状态保留） */
    s_jct      = 0U;
    s_goal_ok  = 0U;
    s_no_spin  = 0U;               /* 新一局：直角自转先允许 */

    s_route_fix = 0U;              /* 新一局，路线还没定 */

    Enter(AUTO_WAIT_VISION);       /* 先进"原地等视觉" */
}

void Auto_Abort(void)
{
    Chassis_EStop();
    Enter(AUTO_WAIT_START);
}

AutoState_t Auto_GetState(void)
{
    return s_state;
}

/* ==================== 状态机主体 ==================== */

void Auto_Task(void)
{
    Track_Read();          /* 每轮都读一遍传感器 */

    /* 60 秒总超时：到点强制停，别让车跑到时间外还在动 */
    if ((s_state != AUTO_WAIT_START) &&
        (s_state != AUTO_STOP) &&
        (s_state != AUTO_FAIL) &&
        ((HAL_GetTick() - s_start_ms) > TOTAL_MAX_MS)) {
        Chassis_EStop();
        Enter(AUTO_STOP);
        return;
    }

    switch (s_state) {

    /* ---------- 0. 等发车 ---------- */
    case AUTO_WAIT_START:
        Chassis_EStop();
        break;

    /* ---------- 0.5 等号码：等到就走，5 秒没等到也走 ----------
       现在路线是写死的（ROUTE_MANUAL），Route_Ready() 第一帧就返回 1，
       这个状态直接穿过去，不会白等 5 秒。 */
    case AUTO_WAIT_VISION:
        Chassis_EStop();                         /* 每 10ms 都发停止，车纹丝不动 */

        if (Route_Ready() != 0U) {               /* 号码有了 */
            s_route_fix = Route_Source();        /* 锁存，后面不再问来源 */
            s_run_ms    = HAL_GetTick();         /* 车从这里开始动：自转时序以它为基准 */
            Enter(AUTO_START);
            break;
        }

        /* 等满 5 秒还没号码：先往前走，路上有了再用。
           注意这里不锁存 —— s_route_fix 保持 0，
           等 AUTO_SELECT 里调 Route_Fixed() 时再补上。 */
        if (Elapsed() > VISION_WAIT_MAX_MS) {
            s_run_ms = HAL_GetTick();            /* 放弃等号码，车从这里开始动 */
            Enter(AUTO_START);
        }
        break;

    /* ---------- 1. 起步：灯全灭，先直着往前找线 ---------- */
    case AUTO_START:
        Drive(BASE_SPEED, 0);
            

        if (Track_OnLineSeen() != 0U) {
            s_seen_line = 1U;        /* 压到起跑线了 */
        }
        /* 压上线、又把它走完（脚下不再是一大片黑）= 到选路区了 */
        if ((s_seen_line != 0U) && (Track_IsFork() == 0U)) {
            Enter(AUTO_SELECT);
        } else if (Elapsed() > START_MAX_MS) {
            Enter(AUTO_SELECT);      /* 保险：一直没压到线也往下走 */
        }
        break;

    /* ---------- 2. 选路：跟线走到 5 路全压的横线口，按视觉定方向，再旋转找线 ---------- */
    case AUTO_SELECT:
    {
        /* 五路同时压黑 = 压在选路的横线上 */
        uint8_t all = ((g_tr.s1 != 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U) &&
                       (g_tr.s4 != 0U) && (g_tr.s5 != 0U)) ? 1U : 0U;

        if (all != 0U) {
            if (s_all_cnt < 255U) { s_all_cnt++; }
        } else if (s_all_cnt < SELECT_ALL_FRAMES) {
            s_all_cnt = 0U;
        }

        /* 连续 SELECT_ALL_FRAMES 帧全压 = 真的压在横线上，不是抖一下 */
        if (s_all_cnt >= SELECT_ALL_FRAMES) {
            uint8_t route = Route_Fixed();          /* 用开局锁存的路线号 */

            /* ★ 先往前走一段，把横线走完再转（跟直角 ALIGN 那一步同理）。
               这一步对所有路线都做，1/2/3 号一样。 */
            if (s_sel_extra < SELECT_EXTRA_FRAMES) {
                s_sel_extra++;
                Drive(BASE_SPEED, 0);
                break;
            }

            /* 方向都套 MIR()：车摆场地右侧时自动整体反过来。
               0 号配置（放左侧）下行为与之前完全一致，不会变。 */
            if (route == 1U)      { s_spin_dir = MIR(-1); }   /* 1 号 */
            else if (route == 3U) { s_spin_dir = MIR(+1); }   /* 3 号 */
            else                  { s_spin_dir = 0;       }   /* 2 号：直行不转 */

            s_all_cnt = 0U;

            if (s_spin_dir != 0) {
                Chassis_EStop();
                Enter(AUTO_CORNER_TURN);   /* 旋转，转到中间三路压到分支线为止 */
            } else {
                Enter(AUTO_TRACE1);        /* 2 号：直着穿过去，交回循迹 */
            }
            break;
        }

        if (all != 0U) {
            Drive(BASE_SPEED, 0);
        } else {
            Drive(BASE_SPEED, (int16_t)Track_Control());
        }
        break;
    }

    /* ---------- 3. 循迹（一直跟线走） ---------- */
    case AUTO_TRACE1:
        if (s_seen_line == 0U) {
            Drive(BASE_SPEED, 0);
            if (Track_OnLineSeen() != 0U) {
                s_seen_line = 1U;
            }
            break;
        }
        //第一次五路全压
        {
            uint8_t n    = (uint8_t)((g_tr.s1 != 0U) + (g_tr.s2 != 0U) + (g_tr.s3 != 0U)
                                   + (g_tr.s4 != 0U) + (g_tr.s5 != 0U));
            uint8_t wide = (((g_tr.s1 != 0U) && (g_tr.s5 != 0U)) || (n >= 4U)) ? 1U : 0U;
            //我一直觉得这里逻辑有问题，尝试上去试一下改逻辑
            //走过了本条路线的实测用时（1 号  / 2 号 / 3 号，从车起步算），

            if (s_no_spin == 0U) {
                uint32_t t_ms  = HAL_GetTick() - s_run_ms;
                uint32_t t_arr = (Route_Fixed() == 1U) ? JCT_T_MS_1
                               : (Route_Fixed() == 3U) ? JCT_T_MS_3
                                                       : JCT_T_MS_2;

                if (t_ms >= t_arr) {
                    s_no_spin = 1U;
                }
            }

            if (s_thru != 0U) {
                if (n <= 1U) {
                    if (s_mid_cnt < 255U) { s_mid_cnt++; }
                } else {
                    s_mid_cnt = 0U;
                }

                if (s_mid_cnt >= JCT_EXIT_FRAMES) {
                    s_mid_cnt = 0U;
                    s_thru    = 0U;
                }

                Drive(BASE_SPEED, 0);
                break;
            }

            if (s_jct == 0U) {
                uint32_t t_ms  = HAL_GetTick() - s_run_ms;
                uint32_t t_arr = JCT_T_MS_2;
                uint8_t  hit   = 0U;

                if (Route_Fixed() == 1U)      { t_arr = JCT_T_MS_1; }
                else if (Route_Fixed() == 3U) { t_arr = JCT_T_MS_3; }

                if (n <= 2U) {
                    if (s_quiet < 60000U) { s_quiet++; }
                } else {
                    s_quiet = 0U;
                }

                if (s_quiet >= JCT_QUIET_FRAMES) {
                    if (wide != 0U) {
                        if (s_jct_cnt < 255U) { s_jct_cnt++; }
                    } else {
                        s_jct_cnt = 0U;
                    }

                    if (s_jct_cnt >= JCT_FRAMES) {
                        hit = 1U;
                    } else if ((t_ms >= t_arr) && (n >= 2U)) {
                        hit = 1U;
                    }
                }

                if (hit != 0U) {
                    s_jct_cnt = 0U;
                    s_quiet   = 0U;
                    s_mid_cnt = 0U;
                    s_jct     = 1U;

                    if (Route_Fixed() == 3U) {       //3号路线特殊，要转一下
                        s_spin_dir = MIR(+1);
                        Chassis_EStop();
                        Enter(AUTO_CORNER_TURN);
                    } else {
                        /* 1 / 2 号：直行穿过 */
                        s_thru = 1U;
                        Drive(BASE_SPEED, 0);
                    }
                    break;
                }
            }
        }
        /* ==================== ② 第 2 个给定时间到点：解开自转，不进圆环 ====================
           两个时间各管一段：
             第 1 个（JCT_T_MS_1/2/3）到点 → 禁止"探头触发的直角自转"，一直到下面的时刻；
             第 2 个（RING_T_MS_1/2/3）到点 → 解开自转，同时开始允许判终点。
           本来这段是"进环 → 绕环 → 出环后才解禁 + 才允许判终点"，
           现在圆环那段整段注释掉，车顺着主线直接跑到终点。
           ★ s_no_spin 在这里清 0，等于以前"出环"那一刻解禁的效果。 */
        if (s_goal_ok == 0U) {
            uint32_t t_ring = (Route_Fixed() == 1U) ? RING_T_MS_1
                            : (Route_Fixed() == 3U) ? RING_T_MS_3
                                                    : RING_T_MS_2;

            if ((HAL_GetTick() - s_run_ms) >= t_ring) {
                s_no_spin  = 0U;    /* ★ 解禁：后面的直角可以正常原地自转 */
                s_goal_cnt = 0U;    /* 从现在重新数，别把进环口那片黑算成终点 */
                s_goal_ok  = 1U;    /* ★ 从这一刻起才允许判终点 */

#if 0   /* ===== 圆环：先不走，整段暂时关掉 =====
           到点不再往环那一侧打舵，也不进 AUTO_LOOP，继续循迹走主线。 */
                int8_t side = Track_RingSide();
                s_ring_dir  = (side != 0) ? (int8_t)(side * RING_DIR_SIGN) : RING_DIR_FIXED;

                Enter(AUTO_LOOP);
                s_loop_ph  = 1U;                     /* ★ 必须写在 Enter 后面 */
                s_loop_cnt = 0U;
                break;
#endif
            }
        }

        /* ==================== ③ 终点 ====================
           只有出环之后，五路全压才算终点。出环前一律不停。 */
        if (s_goal_ok != 0U) {
            if ((g_tr.s1 != 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U) &&
                (g_tr.s4 != 0U) && (g_tr.s5 != 0U)) {
                if (s_goal_cnt < 255U) { s_goal_cnt++; }
            } else {
                s_goal_cnt = 0U;
            }

            if (s_goal_cnt >= GOAL_FRAMES) {
                s_goal_cnt = 0U;
                Chassis_EStop();
                Enter(AUTO_STOP);
                break;
            }
        }

        /* ==================== ④ 丢线怎么走 ====================
           ★ 一定要"连续多帧全白"才算脱线（Track_LostSeen：连续 5 帧 = 50ms）。
             单帧全白不算 —— 车压过接缝、黑线有个砂眼、转弯时探头刚好跨过线头，
             都会出现一两帧全白，按单帧处理会一路点刹车、把头摆正，反而更难跑。

           全白了就直行（turn = 0），不按 Track_Control() 的上次舵量顺过去：
             这条规则第 2 个时间前后都一样，只是解禁之后这段路没有环线领着走，
             顺着上次舵量滑很容易顺着上一个大弯的角度冲出场。

           ★ 这里只管"循迹状态下的脱线"，碰不到直角弯那一套：
             直角是 Track_SideHit() 触发、立刻切进 AUTO_CORNER_ALIGN，
             那个状态里的"等全白"用的是 Track_IsLost() 单帧判据 + 再送 35 帧，
             跟这里完全两套，互不影响。 */
        if (Track_LostSeen() != 0U) {
            Drive(BASE_SPEED, 0);
        } else {
            Drive(BASE_SPEED, (int16_t)Track_Control());
        }
        break;

    /* ---------- 圆环：① 往里拐 → ② 绕环 → ③ 往外切 ----------
       ★ 现在进不去：AUTO_TRACE1 里进环那一段已用 #if 0 关掉，
         这一段先留着不动（接回圆环时把那个 #if 0 删了就行）。 */
    case AUTO_LOOP:
        if (s_loop_ph == 1U) {
            Drive(BASE_SPEED, (int16_t)(RING_TURN * s_ring_dir));

            if (s_loop_cnt < 65535U) { s_loop_cnt++; }
            if (s_loop_cnt >= RING_ENTER_MIN_FRAMES) {
                s_loop_cnt = 0U;
                s_mid_cnt  = 0U;
                s_loop_ph  = 2U;
            }
            break;
        }

        /* ② 绕环：纯循迹，环上只有一根线。
           出口：track.c 报出环事件就用它；报不到就用 RING_LOOP_MAX_FRAMES 兜底，
           免得一直在环里转到 60 秒。 */
        if (s_loop_ph == 2U) {
            Drive(LOOP_SPEED, (int16_t)Track_Control());

            if (s_loop_cnt < 65535U) { s_loop_cnt++; }
            if ((Track_RingEvent() == 2U) || (s_loop_cnt >= RING_LOOP_MAX_FRAMES)) {
                s_loop_cnt = 0U;
                s_mid_cnt  = 0U;
                s_loop_ph  = 3U;
            }
            break;
        }

        /* ③ 往外切：反方向打同样长的时间，切回主道 */
        Drive(BASE_SPEED, (int16_t)(-RING_TURN * s_ring_dir));

        if (s_loop_cnt < 65535U) { s_loop_cnt++; }
        if (s_loop_cnt >= RING_ENTER_MIN_FRAMES) {
            s_loop_cnt = 0U;
            s_mid_cnt  = 0U;
            s_goal_ok  = 1U;             /* ★ 从这一刻起才允许判终点 */
            s_no_spin  = 0U;             /* ★ 同时也解禁：出环之后那个直角是必经的 */
            Enter(AUTO_TRACE1);
        }
        break;

    /* ---------- 直角 ①：先往前送。两步 —— 等全白，再送一段 ---------- */
    case AUTO_CORNER_ALIGN:
        s_corner_ph++;

        /* 第一步还没完成：一直往前走，等探头全白。
           全白 = 拐角那块黑已经从探头下面过去了。 */
        if (s_align_at == 0U) {
            if ((Track_IsLost() != 0U) || (s_corner_ph >= CORNER_ALIGN_FRAMES)) {
                s_align_at = s_corner_ph;   /* 记下"全白"发生在第几帧 */
            }
            Drive(BASE_SPEED, 0);
            break;
        }

        /* 第二步：全白之后车心还差约 4.65cm 才到拐点，再往前送 6cm 左右 */
        if ((s_corner_ph - s_align_at) >= CORNER_EXTRA_FRAMES) {
            Chassis_EStop();
            Enter(AUTO_CORNER_TURN);
        } else {
            Drive(BASE_SPEED, 0);
        }
        break;

   //找线（利用自旋转）
    case AUTO_CORNER_TURN:

        if (Elapsed() < SPIN_STOP_MS) {
            Chassis_EStop();
            break;
        }

        Chassis_Spin(s_spin_dir);
        {
            uint8_t mid = ((g_tr.s2 != 0U) || (g_tr.s3 != 0U) || (g_tr.s4 != 0U)) ? 1U : 0U;

            if (mid == 0U) {
                s_turn_clear = 1U;
            }

            if ((s_turn_clear != 0U) && (mid != 0U)) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }
        }

        if (s_mid_cnt >= 3U) {
            Chassis_EStop();
            Enter(AUTO_TRACE1);      //回去
        }
        break;

    /* ---------- 9. 结束 ---------- */
    case AUTO_STOP:
    case AUTO_FAIL:
    default:
        Chassis_EStop();
        break;
    }
}