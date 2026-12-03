#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "vision_simulation.h"
#include "main.h"

/* ==================== 可调参数，现场改这里 ==================== */

/* 车身朝向：-1 = 车倒着跑（车头朝地图外，车尾朝赛道） */
#define BODY_DIR          (-1)


#define BASE_SPEED        75     /* 循迹基础速度 */
#define LOOP_SPEED        75    /* 圆环里再慢一点 */


/* 选路：5 路全压连续这么多帧，才算真的到了选路的横线口 */
#define SELECT_ALL_FRAMES  3U


#define START_MAX_MS      3000U   /* 起步直行找线，3 秒还没压到线就往下走 */
#define TOTAL_MAX_MS      60000U  /* 规则：60 秒总超时，到点强制停 */


#define CORNER_ALIGN_FRAMES  60U

/* 全白之后还要再往前送多少帧 */
#define CORNER_EXTRA_FRAMES  10U

/* 圆环：往环内拐 / 往环外切 的偏转量（±1000 是满舵）
   太小拐不进去、太大直接冲过环道，现场按实际环形从 400~800 里调 */
#define RING_TURN         600

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint8_t     s_route     = 2U;      /* 视觉给的路线号 1/2/3 */
static uint8_t     s_seen_line    = 0U;   /* 已经见过线 */
static uint8_t     s_last_light = LIGHT_RED;   /* 上一帧灯色，用来抓"刚变绿"的那一刻 */
static int8_t      s_spin_dir  = 0;       /* 直角往哪边转：+1 / -1，触发那一刻定下来 */
static uint16_t    s_corner_ph = 0U;      /* 直角两步各自走到第几帧 */
static uint16_t    s_align_at  = 0U;      /* 走到全白时是第几帧，用来算"再送多远" */
static uint8_t     s_mid_cnt   = 0U;      /* 转的时候，中间三路连续看到线的帧数 */
static uint8_t     s_all_cnt   = 0U;      /* 选路：5 路全压连续帧数 */
static uint8_t     s_turn_clear = 0U;     /* 转的时候已经离开"原来那条线"了 */
static int8_t      s_ring_dir  = 0;       /* 环在哪边：+1 左 / -1 右 */
static uint8_t     s_loop_ph   = 0U;      /* 圆环三步：1 往里拐 / 2 绕环 / 3 往外切 */
static uint8_t     s_ring_lock = 0U;      /* 刚出环，特征还没消失，先锁住不判 */
static uint8_t     s_goal_ok   = 0U;      /* 已经出环，之后再遇到五路全压就是终点 */



static void Enter(AutoState_t naijiang)
{
    s_state    = naijiang;
    s_state_ms = HAL_GetTick();  //时间戳
    s_seen_line    = 0U;
    s_last_light   = LIGHT_RED;   /* 换状态时把灯色记录复位，别拿上一个状态的 */
    s_corner_ph    = 0U;          /* 直角两步的帧计数，换状态从 0 开始 */
    s_align_at     = 0U;
    s_mid_cnt      = 0U;
    s_all_cnt      = 0U;
    s_turn_clear   = 0U;
    s_loop_ph      = 0U;          /* 圆环的三步每次换状态都从"没开始"算起 */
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

    s_ring_lock = 0U;      /* Enter 不复位它，重新发车要手动清 */
    s_goal_ok   = 0U;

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
            uint8_t route = Vision_GetRoute();      /* 这一刻问视觉 */

            if (route == 1U)      { s_spin_dir = +1; }   /* 1 号：往左转 */
            else if (route == 3U) { s_spin_dir = -1; }   /* 3 号：往右转 */
            else                  { s_spin_dir = 0;  }   /* 2 号：直行不转 */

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

            /* 全白很久 = 线真的断了，直着穿过去；
        只丢了几帧（<50ms）还是让 Track_Control 按上次方向修一下 */
            if (Track_LostSeen() != 0U) {
                Drive(BASE_SPEED, 0);
            } else {
                Drive(BASE_SPEED, (int16_t)Track_Control());
            }


        /* ---------- 圆环入口 ----------
           中间那一路 + 某一侧最外同时压线，而它们中间隔的那一路是白的，
           这就是圆环张开的口子。五路全压（选路口、三条合并点）时中间是黑的，
           永远进不了这个条件 —— 所以这里不用再记"现在走到哪一段"。

           s_ring_lock：刚出环那一刻特征还没消失，先锁住不判，
           等特征消失（Track_RingSeen 变 0）才解锁，避免一出去又被拉回来。 */
        if (s_ring_lock == 0U) {
            int8_t rd = Track_RingDir();

            if (rd != 0) {
                s_ring_dir = rd;            /* +1 环在 s1 那侧 / -1 在 s5 那侧 */
                Enter(AUTO_LOOP);
                s_loop_ph  = 1U;            /* ① 先往环内拐 */
                break;
            }
        } else if (Track_RingSeen() == 0U) {
            s_ring_lock = 0U;               /* 特征过去了，解锁 */
        }
            /* ---------- 终点：圆环之后，再遇到五路全压就停车 ----------
   整条赛道上五路全压出现好几次（起跑线、选路口、合并点），
   所以必须用 s_goal_ok 拦住 —— 只有出环之后遇到的才算终点。
   终点线后面马上会误报五路全压，但那时候车已经停住了，无所谓。 */
            if (s_goal_ok != 0U) {
                if ((g_tr.s1 != 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U) &&
                    (g_tr.s4 != 0U) && (g_tr.s5 != 0U)) {
                    if (s_all_cnt < 255U) { s_all_cnt++; }
                    } else {
                        s_all_cnt = 0U;
                    }

                /* 连续 5 帧全压才算，防走线时抖一下 */
                if (s_all_cnt >= 5U) {
                    s_all_cnt = 0U;
                    Chassis_EStop();
                    Enter(AUTO_STOP);
                    break;
                }
            }


        /* ---------- 隧道口：看到红绿灯就停车等绿灯 ----------
           线是从起点一直连到终点的，隧道里也有线，洞口没有任何"线断开"的特征，
           所以这里不做距离、不做时间 —— 眼睛看到灯 = 到洞口。 */
        if (Vision_LightSeen() != 0U) {
            Chassis_EStop();
            Vision_ResetLight();                /* 灯序从现在重新计时 */
            Enter(AUTO_WAIT_GREEN);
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
         ① 往里拐 —— 往环那一侧打方向，把车头顶进环道
         ② 绕环   —— 跟环道上的线走
         ③ 往外切 —— 反方向打，从环里切回主道
       进和出用的是同一个特征（中间 + 最外，中间空），区别只在打的方向相反。
       ============================================================ */
    case AUTO_LOOP:
        /* ---------- ① 往里拐 ---------- */
        if (s_loop_ph == 1U) {
            /* 往环张开的那一侧打：s_ring_dir=+1 就往 s1 那侧，
               turn 为正 = 车头往右摆，正好是这个方向 */
            Drive(BASE_SPEED, (int16_t)(RING_TURN * s_ring_dir));

            /* 两边最外都灭了、脚下还压着线 = 已经拐进环道，线回到中间来了 */
            if ((g_tr.s1 == 0U) && (g_tr.s5 == 0U) && (Track_IsOnLine() != 0U)) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }

            if (s_mid_cnt >= 3U) {
                s_mid_cnt = 0U;
                s_loop_ph = 2U;          /* 进去了，开始绕 */
            }
            break;
        }

        /* ---------- ② 绕环：纯循迹 ---------- */
        if (s_loop_ph == 2U) {
            Drive(LOOP_SPEED, (int16_t)Track_Control());

            /* 又看到那个张开的特征 = 绕了一圈回到出口 */
            {
                int8_t rd = Track_RingDir();

                if (rd != 0) {
                    s_ring_dir = rd;     /* 出口在哪边就以哪边为准 */
                    s_loop_ph  = 3U;
                    s_mid_cnt  = 0U;
                }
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

        if (s_mid_cnt >= 3U) {
            s_mid_cnt   = 0U;
            s_loop_ph   = 0U;
            s_ring_lock = 1U;  /* 特征还没散，先锁住，等它消失再判下一次 */
            s_goal_ok   = 1U;             /* 环走完了，后面再遇到五路全压就是终点 */
            Enter(AUTO_TRACE1);
        }
        break;

    /* ============================================================
       等绿灯 → 二段循迹
       ============================================================ */

    /* ---------- 6. 等绿灯（红灯期间绝对不能动） ---------- */
    case AUTO_WAIT_GREEN:
        Chassis_EStop();
        {
            uint8_t light = Vision_GetLight();

            /* 必须等"刚变绿"的那一帧才起步。
               绿灯只有 3~5 秒，看到"上一帧不是绿、这一帧是绿"就走。 */
            if ((light == LIGHT_GREEN) && (s_last_light != LIGHT_GREEN)) {
                Enter(AUTO_TRACE2);       /* 隧道里有线，绿灯一亮直接循迹穿过去 */
            }
            s_last_light = light;
        }
        break;

    /* ---------- 7. 第二段循迹：一直跟线走，线到头就停 ---------- */
    case AUTO_TRACE2:
        /* 绿灯刚亮时车还停在洞口前，前面就是线，直接循迹。
           万一那一刻正好在断线上（全白），先直行，压到线立刻接管。 */
        if (Track_OnLineSeen() != 0U) {
            s_seen_line = 1U;
            Drive(BASE_SPEED, (int16_t)Track_Control());
        } else {
            Drive(BASE_SPEED, 0);
        }

        /* 见过线之后又丢线 = 线到头了 */
        if ((s_seen_line != 0U) && (Track_LostSeen() != 0U)) {
            Chassis_EStop();
            Enter(AUTO_STOP);
        }
        break;

    /* ==================== 关掉的部分结束 ==================== */

    /* ---------- 9. 结束 ---------- */
    case AUTO_STOP:
    case AUTO_FAIL:
    default:
        Chassis_EStop();
        break;
    }
}