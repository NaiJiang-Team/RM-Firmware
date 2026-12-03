#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "vision_simulation.h"
#include "main.h"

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
       圆环 Track_RingSide()
     这些是看线判的，场地镜像后线也跟着镜像，它们自己就会给出
     正确的方向；再乘一次就反了。

   以后新写任何固定方向的旋转，套一层就行：
       Chassis_Spin(MIR(-1));
       Drive(BASE_SPEED, (int16_t)(RING_TURN * s_ring_dir * MIRROR_DIR));
   ======================================================== */
#define FIELD_SIDE_RIGHT   0
#define MIRROR_DIR         ((FIELD_SIDE_RIGHT != 0) ? (-1) : (+1))
#define MIR(d)             ((d) * MIRROR_DIR)


#define BASE_SPEED        75     /* 循迹基础速度 */


/* 选路口：累计评分门槛。
   车走线时会左右摆，探头图案在相邻几种之间来回抖，
   "连续 3 帧都是同一个精确图案"这种判定会永远凑不齐。
   所以改成漏桶计分：
       满足条件  +1
       不满足    -1（不低于 0）
       累计到 5 就触发
   抖动着满足几次也能攒够，而偶然一次噪声只会 +1 然后被减回去。
   门槛调大 = 更保守（要走更近才认），调小 = 更早触发。 */
#define SELECT_SCORE_MAX   5U


#define START_MAX_MS      3000U   /* 起步直行找线，3 秒还没压到线就往下走 */
#define TOTAL_MAX_MS      60000U  /* 规则：60 秒总超时，到点强制停 */


#define CORNER_ALIGN_FRAMES  60U

/* 全白之后还要再往前送多少帧 */
#define CORNER_EXTRA_FRAMES  10U

/* 圆环：环内循迹速度，比主道慢一点（环道窄，快了容易甩出去） */
#define LOOP_SPEED           60

/* 圆环：往里拐 / 往外切 的偏转量（±1000 是满舵）。
   太小拐不进环道，太大直接冲过头，现场从 400~800 里调。 */
#define RING_TURN            600

/* 圆环：判出进环后，往外打的方向持续到"两边最外都灭了"连续多少帧 */
#define RING_ENTER_FRAMES     3U

/* 圆环方向符号：只影响"往里拐 / 往外切"这两下的正负。
   s_ring_dir 是 Track_RingSide() 从传感器读的，换场地它会自己跟着变，
   所以正常情况下**不用动这里**。

   只有一种情况要改：实测发现车判对进环了、但方向拐反了（往环的
   反方向打）。那说明 s1/s5 和车体左右的对应关系跟我们以为的反了 ——
   把这里改成 -1 就行，不用动别的。 */
#define RING_DIR_SIGN         (+1)

/* 旋转找线的退出条件在 AUTO_CORNER_TURN 里：
   "中间三路压到线 + 连续 3 帧" 就够了，不要再加"只能剩几路"的限制 ——
   直角和交汇区转到位的时候，线上正常就是 2~3 路，加了就永远停不下来。 */

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint8_t     s_route     = 2U;      /* 视觉给的路线号 1/2/3 */
static uint8_t     s_seen_line    = 0U;   /* 已经见过线 */
static int8_t      s_spin_dir  = 0;       /* 直角往哪边转：+1 / -1，触发那一刻定下来 */
static uint16_t    s_corner_ph = 0U;      /* 直角两步各自走到第几帧 */
static uint16_t    s_align_at  = 0U;      /* 走到全白时是第几帧，用来算"再送多远" */
static uint8_t     s_mid_cnt   = 0U;      /* 转的时候，中间三路连续看到线的帧数 */
static uint8_t     s_all_cnt   = 0U;      /* 选路：交叉口的累计评分（漏桶） */
static int8_t      s_ring_dir  = 0;       /* 环在哪一侧：+1 / -1（传感器给的） */
static uint8_t     s_loop_ph   = 0U;      /* 圆环三步：1 往里拐 / 2 绕环 / 3 往外切 */
static uint8_t     s_passing   = 0U;      /* 选路：已经判完全压，正在直行穿过交汇区 */
static uint8_t     s_turn_clear = 0U;     /* 转的时候已经离开"原来那条线"了 */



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
    s_loop_ph      = 0U;          /* 圆环三步每次换状态都从"没开始"算起 */
    s_passing      = 0U;          /* 选路的"直行穿过交汇区"也从头算 */
}

static uint32_t Elapsed(void)   //计算时间
{
    return HAL_GetTick() - s_state_ms;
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

    /* 视觉给的 1/2/3；还没准备好就按 2（直行）处理 */
    s_route    = (Vision_RouteReady() != 0U) ? Vision_GetRoute() : 2U;
    s_start_ms = HAL_GetTick();

    Enter(AUTO_START);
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

    /* ---------- 2. 选路：跟线走到 5 路全压的横线口，按视觉决定转还是直行 ---------- */
    case AUTO_SELECT:
    {
        /* 已经判完全压、正在直行穿过交汇区：
           要一直走到"单线"才交回循迹，不然会从支线中间开始跟线。 */
        if (s_passing != 0U) {
            uint8_t n = (uint8_t)((g_tr.s1 != 0U) + (g_tr.s2 != 0U) + (g_tr.s3 != 0U)
                                + (g_tr.s4 != 0U) + (g_tr.s5 != 0U));

            if (n <= 1U) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }

            if (s_mid_cnt >= 3U) {
                s_mid_cnt = 0U;
                Enter(AUTO_TRACE1);        /* 线收成一根了，交给循迹 */
                break;
            }

            Drive(BASE_SPEED, 0);          /* 还在交汇区里，直着走 */
            break;
        }

        /* 三条路线交汇处：左右两端同时压线（中间亮不亮都不管）。
           s1 和 s5 中间隔 6cm，一根连续的线不可能同时压住两端，
           所以只要两端同时压线，脚下就一定是分叉的地方。
           ★ 不要求"中间三路必须全空"：车一摆中间就会时不时压上，
             要求全空永远凑不齐。
           ★ 也不要求连续：用漏桶累计，抖着满足几次也能攒够分。 */
        {
            uint8_t wide = ((g_tr.s1 != 0U) && (g_tr.s5 != 0U)) ? 1U : 0U;

            if (wide != 0U) {
                if (s_all_cnt < 30U) { s_all_cnt++; }   /* 满足：加分 */
            } else if (s_all_cnt > 0U) {
                s_all_cnt--;                            /* 不满足：减分，不归零 */
            }

            if (s_all_cnt >= SELECT_SCORE_MAX) {
                uint8_t route = Vision_GetRoute();      /* 这一刻问视觉 */
                s_all_cnt = 0U;

                if (route == 3U) {
                    /* 3 号：到交汇处车头方向本来就不对着主线，必须转，
                       转到中间三路压到线为止（和直角用同一套退出条件）。
                       套 MIR()：换场地时自动整体反过来。 */
                    s_spin_dir = MIR(+1);
                    Chassis_EStop();
                    Enter(AUTO_CORNER_TURN);
                } else {
                    /* 1 号 / 2 号：绝对不转，直行穿过整个交汇区，
                       一直走到单线才交回循迹（见上面的 s_passing 分支）。 */
                    s_spin_dir = 0;
                    s_passing  = 1U;
                    s_mid_cnt  = 0U;
                }
                break;
            }

            /* 还在往交汇口走：跟着线走，别死直行被弯带偏 */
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

        /* 圆环入口：track.c 那边六段时序走完才会报这个事件。
           事件是"读一次就清零"的，所以这里只会进来一次，不会重复触发。 */
        if (Track_RingEvent() == 1U) {
            s_ring_dir = (int8_t)(Track_RingSide() * RING_DIR_SIGN);
            if (s_ring_dir != 0) {
                Chassis_EStop();
                Enter(AUTO_LOOP);
                s_loop_ph = 1U;                /* ★ 必须写在 Enter 之后，不然被清零 */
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
       圆环：一个状态，用 s_loop_ph 分三步
         ① 往里拐 —— 往环张开的那一侧打方向，把车头顶进环道
         ② 绕环   —— 跟着环道上的线走
         ③ 往外切 —— 反方向打，从环里切回主道

       进和出是同一个特征（中间 + 一侧最外、中间空），
       区别只在 track.c 里记着"人已经进环了"，第二次看到就是出口。

       方向 s_ring_dir 来自传感器，场地镜像后它自己会跟着变，
       所以这里不乘 MIR()。
       ============================================================ */
    case AUTO_LOOP:
        /* ---------- ① 往里拐 ---------- */
        if (s_loop_ph == 1U) {
            Drive(BASE_SPEED, (int16_t)(RING_TURN * s_ring_dir));

            /* 两边最外都灭了、脚下还压着线 = 已经拐进环道，线回到中间来了 */
            if ((g_tr.s1 == 0U) && (g_tr.s5 == 0U) && (Track_IsOnLine() != 0U)) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }

            if (s_mid_cnt >= RING_ENTER_FRAMES) {
                s_mid_cnt = 0U;
                s_loop_ph = 2U;              /* 进去了，开始绕 */
            }
            break;
        }

        /* ---------- ② 绕环：纯循迹 ---------- */
        if (s_loop_ph == 2U) {
            if (Track_LostSeen() != 0U) {
                Drive(LOOP_SPEED, 0);        /* 环里断线也别满舵，直着滑过去 */
            } else {
                Drive(LOOP_SPEED, (int16_t)Track_Control());
            }

            /* 又看到张开 = 绕回出口 */
            if (Track_RingEvent() == 2U) {
                s_loop_ph = 3U;
                s_mid_cnt = 0U;
            }
            break;
        }

        /* ---------- ③ 往外切 ---------- */
        Drive(BASE_SPEED, (int16_t)(-RING_TURN * s_ring_dir));

        if ((g_tr.s1 == 0U) && (g_tr.s5 == 0U) && (Track_IsOnLine() != 0U)) {
            if (s_mid_cnt < 255U) { s_mid_cnt++; }
        } else {
            s_mid_cnt = 0U;
        }

        if (s_mid_cnt >= RING_ENTER_FRAMES) {
            s_mid_cnt = 0U;
            s_loop_ph = 0U;
            Enter(AUTO_TRACE1);              /* 切出主道，继续循迹 */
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