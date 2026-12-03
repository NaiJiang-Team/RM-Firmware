#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "main.h"
#include "vision_rx.h"

/* ==================== 可调参数，现场改这里 ==================== */

/* 车身朝向：-1 = 车倒着跑（车头朝地图外，车尾朝赛道） */
#define BODY_DIR          (-1)


/* ============ 赛前手动配置：车摆在场地哪一侧 ============
   比赛场地左右完全对称，同一份地图，车可能摆左边也可能摆右边。
   摆哪边，所有"我们写死的转向"就要整体反一次，否则车会拐向反方向。

   这里只改一个数字：

       0 = 车放场地左侧（默认）
       1 = 车放场地右侧（所有固定转向全部镜像）

   ★ 需要乘 MIR() 的（写死的方向）：
       视觉选路后 route 1/3 的旋转
       合并点 / 圆环入口的旋转
       圆环往里拐、往外切的偏转量

   ★ 绝对不要乘 MIR() 的（传感器判出来的方向）：
       直角 Track_SideDir()
       圆环 Track_RingDir()
     这些是看线判的，场地镜像后线也跟着镜像，它们自己就会给出
     正确的方向；再乘一次就反了。

   以后新写任何固定方向的旋转，套一层就行：
       Chassis_Spin(MIR(-1));
       Drive(BASE_SPEED, (int16_t)(RING_TURN * s_ring_dir * MIRROR_DIR));
   ======================================================== */
#define FIELD_SIDE_RIGHT   0
#define MIRROR_DIR         ((FIELD_SIDE_RIGHT != 0) ? (-1) : (+1))
#define MIR(d)             ((d) * MIRROR_DIR)


#define BASE_SPEED        150    /* 循迹基础速度 */


/* 选路：5 路全压连续这么多帧，才算真的到了选路的横线口 */
#define SELECT_ALL_FRAMES  3U


#define START_MAX_MS      3000U   /* 起步直行找线，3 秒还没压到线就往下走 */
#define TOTAL_MAX_MS      60000U  /* 规则：60 秒总超时，到点强制停 */

/* 发车后原地等视觉号码：最多等这么久，等不到就先走（路上识别到再用） */
#define VISION_WAIT_MAX_MS  5000U
/* 实在没有号码时走哪条：2 = 中间路线 */
#define ROUTE_DEFAULT       2U


#define CORNER_ALIGN_FRAMES  60U

/* 全白之后还要再往前送多少帧 */
#define CORNER_EXTRA_FRAMES  10U

/* ================ 以下都是"圆环"相关，别的地方不用 ================ */

/* 汇合点：三条路并回一条线的地方。1/2 号直行，3 号自转找单线。
   判据：脚下是多条线（s1&&s5 或者压到 4 路以上）。
   前面必须先有 JCT_QUIET_FRAMES 帧窄线，避免刚离开分岔口就误判。 */
#define JCT_QUIET_FRAMES     30U
#define JCT_FRAMES           2U
#define JCT_EXIT_FRAMES      3U

/* 圆环：往里拐 / 往外切 的偏转量（±1000 是满舵） */
#define RING_TURN            600
/* 圆环：环内循迹速度 */
#define LOOP_SPEED           60
/* 圆环：往里拐之后，等"两边最外都灭 + 中间有线"连续多少帧才算进了环道 */
#define RING_ENTER_FRAMES    3U
/* 圆环方向符号：只影响"往里拐/往外切"的正负，跟场地无关 */
#define RING_DIR_SIGN        (+1)

/* 圆环出环之后才允许判"终点五路全压停车" */
#define GOAL_FRAMES          5U

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint8_t     s_seen_line    = 0U;   /* 已经见过线 */
static int8_t      s_spin_dir  = 0;       /* 直角往哪边转：+1 / -1，触发那一刻定下来 */
static uint16_t    s_corner_ph = 0U;      /* 直角两步各自走到第几帧 */
static uint16_t    s_align_at  = 0U;      /* 走到全白时是第几帧，用来算"再送多远" */
static uint8_t     s_mid_cnt   = 0U;      /* 转的时候，中间三路连续看到线的帧数 */
static uint8_t     s_all_cnt   = 0U;      /* 选路：5 路全压连续帧数 */
static uint8_t     s_turn_clear = 0U;     /* 转的时候已经离开"原来那条线"了 */

/* 锁存的路线号：0 = 还没定。定了就不再变，视觉后面发什么都不影响。 */
static uint8_t     s_route_fix = 0U;

/* ---- 汇合点：整条线上只有一处，车只经过它一次，判完就不再判 ---- */
static uint8_t     s_jct       = 0U;      /* 0 还没处理 / 1 已处理 */
static uint16_t    s_quiet     = 0U;      /* 连续"窄线"帧数 */
static uint8_t     s_jct_cnt   = 0U;      /* 多线连续帧数 */
static uint8_t     s_thru      = 0U;      /* 正在直行穿过汇合点 */

/* ---- 圆环 ---- */
static int8_t      s_ring_dir  = 0;       /* 环在哪一侧：+1 / -1（传感器给的） */
static uint8_t     s_loop_ph   = 0U;      /* 1 往里拐 / 2 绕环 / 3 往外切 */
static uint8_t     s_goal_ok   = 0U;      /* 已经出环，之后五路全压才是终点 */
static uint8_t     s_goal_cnt  = 0U;      /* 终点五路全压连续帧数 */



static void Enter(AutoState_t naijiang)
{
    s_state    = naijiang;
    s_state_ms = HAL_GetTick();  //时间戳
    s_seen_line    = 0U;
    s_corner_ph    = 0U;          /* 直角两步的帧计数，换状态从 0 开始 */
    s_align_at     = 0U;
    s_mid_cnt      = 0U;
    s_all_cnt      = 0U;
    s_turn_clear   = 0U;

    /* 这几个每换状态都要重来；s_jct / s_goal_ok 故意不清，要跨状态保留 */
    s_quiet        = 0U;
    s_jct_cnt      = 0U;
    s_thru         = 0U;
    s_loop_ph      = 0U;
    s_goal_cnt     = 0U;
}

static uint32_t Elapsed(void)   //计算时间
{
    return HAL_GetTick() - s_state_ms;
}

/* 取路线号：优先用锁存的；还没锁就现场问一次，问到了立刻锁住；
   实在没有就按 2 号（中间路线），绝不让状态机拿到 0。
   为什么要"锁"：视觉每 100ms 重发，但到路口那一刻未必正好有数据；
   锁住之后，超时、丢帧、串口抖动都跟路线号无关了。 */
static uint8_t Route_Fixed(void)
{
    if (s_route_fix == 0U) {
        uint8_t r = Vision_GetRoute();
        if (r != 0U) {
            s_route_fix = r;
        }
    }
    return (s_route_fix != 0U) ? s_route_fix : ROUTE_DEFAULT;
}

/* 循迹：边走边摆头。
   base  = 走多快，turn = 车头往哪摆（来自 Track_Control，±1000）
   只有"走"要乘 BODY_DIR（车倒着跑）；摆头方向不受车头朝向影响，
   它只跟探头装法有关，那个符号在底盘任务里，这里不要碰。

   ============ 直角：两步走，交给状态机 ============
   Track_SideHit() = "最左边连续压 2~3 路" 或 "最右边连续压 2~3 路"，
   连续 TR_SIDE_FRAMES 帧成立。
   一旦成立，不要在这里直接转，而是跳到状态机：
      ① AUTO_CORNER_ALIGN  直行，直到探头全白（再送一段，车身中心到拐点上）
      ② AUTO_CORNER_TURN   原地转，直到中间三路压到线，转完直接回 AUTO_TRACE1
   为什么先往前送再转：拐角的黑块很大，判断成立的瞬间，车还在黑块上，
   这时转是绕着黑块的边角转，转完车就偏出去半个车长。
   往前送到"看不见黑线"，车身中心差不多压在拐点上，这时候转才落得准。

   ============ 非直角：边走边摆头，转弯自动减速 ============ */

static void Drive(int16_t base, int16_t turn)
{
    /* 直角判定只在"已经上线、正在循迹"时才生效。
       为什么加这个门：
         AUTO_START（直行找线）和 AUTO_SELECT（选路偏转）本来就没有直角，
         而发车时探头正压在起跑线上 —— 那是条横线，5 路全压，
         不加门会一按 L 就原地转起来。
         s_seen_line 判断的是"真正循迹了没有"，选路刚结束还没压到线
         的那几十毫秒也一并排除。 */
    if ((s_state == AUTO_TRACE1) && (s_seen_line != 0U) && (Track_SideHit() != 0U)) {
        /* 触发：把方向定下来，然后进直角三步的第一步 */
        s_spin_dir = (turn > 0) ? (+1) : (-1);
        Chassis_EStop();
        Enter(AUTO_CORNER_ALIGN);
        return;
    }

    /* 正常循迹：转弯自动减速，转向越大前进越慢（满舵降到 40%） */
    {
        int16_t at = (turn < 0) ? (int16_t)(-turn) : turn;
        int16_t b  = (int16_t)((int32_t)base * (1000 - (at * 3) / 5) / 1000);

        Chassis_Drive((int16_t)(b * BODY_DIR), turn);
    }
}

/* ==================== 对外接口 ==================== */

void Auto_Start(void)
{
    Chassis_EStop();
    Track_Init();
    Vision_Init();

    s_start_ms = HAL_GetTick();

    /* 这两个只能在发车时清，不能放 Enter（要跨状态保留） */
    s_jct      = 0U;
    s_goal_ok  = 0U;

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

    /* ---------- 0.5 等视觉：原地等号码，等到就走，5 秒没等到也走 ---------- */
    case AUTO_WAIT_VISION:
        Chassis_EStop();                         /* 每 10ms 都发停止，车纹丝不动 */

        if (Vision_RouteReady() != 0U) {         /* 视觉确认了（连续两次一致） */
            s_route_fix = Vision_GetRoute();     /* 锁存，后面不再依赖视觉 */
            s_start_ms  = HAL_GetTick();         /* 60 秒从现在开始算 */
            Enter(AUTO_START);
            break;
        }

        /* 等满 5 秒还没号码：先往前走，路上识别到了再用。
           注意这里不锁存 —— s_route_fix 保持 0，
           等 AUTO_SELECT 里调 Route_Fixed() 时再补上。 */
        if (Elapsed() > VISION_WAIT_MAX_MS) {
            s_start_ms = HAL_GetTick();          /* 60 秒从现在开始算 */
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
        } else {
            s_all_cnt = 0U;
        }

        /* 连续 SELECT_ALL_FRAMES 帧全压 = 真的压在横线上，不是抖一下 */
        if (s_all_cnt >= SELECT_ALL_FRAMES) {
            uint8_t route = Route_Fixed();          /* 用开局锁存的路线号 */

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

        /* 还没压上横线：跟着线走，别死直行被弯带偏
           已经压上横线（在计数）：直着穿过去，这时候摆头没意义 */
        if (all != 0U) {
            Drive(BASE_SPEED, 0);
        } else {
            Drive(BASE_SPEED, (int16_t)Track_Control());
        }
        break;
    }

    /* ---------- 3. 循迹（一直跟线走） ---------- */
    case AUTO_TRACE1:
        /* 选路刚结束那一下可能还没压到线，先直着找，别当成"丢线到洞口" */
        if (s_seen_line == 0U) {
            Drive(BASE_SPEED, 0);
            if (Track_OnLineSeen() != 0U) {
                s_seen_line = 1U;
            }
            break;
        }

        /* ==================== ① 汇合点 ====================
           三条路并回一条线的那个点，全车只经过一次。
             1 号 / 2 号：直行穿过
             3 号      ：原地自转，转到单线（和分岔口同一套）
           判据：脚下是多条线（s1&&s5 或压到 4 路以上）。
           前面必须先有 JCT_QUIET_FRAMES 帧窄线，刚离开分岔口不会误判。
           ================================================== */
        {
            uint8_t n    = (uint8_t)((g_tr.s1 != 0U) + (g_tr.s2 != 0U) + (g_tr.s3 != 0U)
                                   + (g_tr.s4 != 0U) + (g_tr.s5 != 0U));
            uint8_t wide = (((g_tr.s1 != 0U) && (g_tr.s5 != 0U)) || (n >= 4U)) ? 1U : 0U;

            if (s_thru != 0U) {
                /* 正在直行穿过汇合点：走到只剩单线才算出去 */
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
                        s_jct_cnt = 0U;
                        s_quiet   = 0U;
                        s_mid_cnt = 0U;
                        s_jct     = 1U;          /* 汇合点只处理一次 */

                        if (Route_Fixed() == 3U) {
                            /* 3 号：自转找单线 */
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
        }

        /* ==================== ② 圆环入口 ====================
           track.c 里"张开 → 合拢 → 再张开"走完才会报进环事件。
           读到 1 就进环：① 往里拐 → ② 绕环 → ③ 往外切。 */
        if (Track_RingEvent() == 1U) {
            s_ring_dir = (int8_t)(Track_RingSide() * RING_DIR_SIGN);
            if (s_ring_dir != 0) {
                Enter(AUTO_LOOP);
                s_loop_ph = 1U;              /* ★ 必须写在 Enter 后面 */
                break;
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

        /* 全白很久 = 线真的断了，直着穿过去；
           只丢了几帧（<50ms）还是让 Track_Control 按上次方向修一下 */
        if (Track_LostSeen() != 0U) {
            Drive(BASE_SPEED, 0);
        } else {
            Drive(BASE_SPEED, (int16_t)Track_Control());
        }
        break;

    /* ---------- 圆环：① 往里拐 → ② 绕环 → ③ 往外切 ---------- */
    case AUTO_LOOP:
        /* ① 往里拐：往环张开的那一侧打，直到两边最外都灭了、中间压着线 */
        if (s_loop_ph == 1U) {
            Drive(BASE_SPEED, (int16_t)(RING_TURN * s_ring_dir * MIRROR_DIR));

            if ((g_tr.s1 == 0U) && (g_tr.s5 == 0U) && (Track_IsOnLine() != 0U)) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }

            if (s_mid_cnt >= RING_ENTER_FRAMES) {
                s_mid_cnt = 0U;
                s_loop_ph = 2U;
            }
            break;
        }

        /* ② 绕环：纯循迹，环上只有一根线 */
        if (s_loop_ph == 2U) {
            Drive(LOOP_SPEED, (int16_t)Track_Control());

            if (Track_RingEvent() == 2U) {   /* 又出现"向外分开" = 出口 */
                s_loop_ph = 3U;
                s_mid_cnt = 0U;
            }
            break;
        }

        /* ③ 往外切：反方向打，切回主道 */
        Drive(BASE_SPEED, (int16_t)(-RING_TURN * s_ring_dir * MIRROR_DIR));

        if ((g_tr.s1 == 0U) && (g_tr.s5 == 0U) && (Track_IsOnLine() != 0U)) {
            if (s_mid_cnt < 255U) { s_mid_cnt++; }
        } else {
            s_mid_cnt = 0U;
        }

        if (s_mid_cnt >= RING_ENTER_FRAMES) {
            s_mid_cnt  = 0U;
            s_goal_ok  = 1U;             /* ★ 从这一刻起才允许判终点 */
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

    /* ---------- 旋转找线：转到中间三路压到线为止（选路 / 直角共用） ---------- */
    case AUTO_CORNER_TURN:
        Chassis_Spin(s_spin_dir);

        /* 唯一的退出条件：中间三路（s2/s3/s4）任意一路压到线。
           没有固定度数、没有时间上限 —— 弯是几度就转到几度。
           要求连续 3 帧，防止转的过程中扫过线的边缘、抖一下就误停。

           选路是压着横线进来的，这时候中间三路本来就有黑，
           不先转出去就会"一进来就找到线"。所以先等中间三路全灭
           （= 已经转离原来那条横线），之后再压到线才是分支的线。
           直角进来时中间本来就是全白，第一帧就放行，行为不变。 */
        {
            uint8_t mid = ((g_tr.s2 != 0U) || (g_tr.s3 != 0U) || (g_tr.s4 != 0U)) ? 1U : 0U;

            if (mid == 0U) {
                s_turn_clear = 1U;          /* 已经转离旧线 */
            }

            if ((s_turn_clear != 0U) && (mid != 0U)) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }
        }

        if (s_mid_cnt >= 3U) {
            Chassis_EStop();
            Enter(AUTO_TRACE1);       /* 对准了，交回循迹 */
        }
        break;

    /* ============================================================
       等绿灯 → 二段循迹
       ============================================================ */

    /* ---------- 9. 结束 ---------- */
    case AUTO_STOP:
    case AUTO_FAIL:
    default:
        Chassis_EStop();
        break;
    }
}