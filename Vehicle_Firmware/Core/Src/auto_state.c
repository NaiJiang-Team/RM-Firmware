#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "vision_simulation.h"
#include "main.h"

/* ==================== 可调参数，现场改这里 ==================== */

/* 车身朝向：-1 = 车倒着跑（车头朝地图外，车尾朝赛道） */
#define BODY_DIR          (-1)

/* 速度，行进坐标系，-1000~+1000
   注意：这里不是"指令/1000 × 0.266 m/s"那种线性换算，实测对不上。
   编码器每圈实际计数比代码里写的 1040 少，PID 看到的转速偏小，
   于是一路上压，实际跑得比算出来的快得多。而且低速段和高速段
   不成比例（高速时电机会先撞到自己的极限）。
   ↓ 这一行以下面这条实测为准，别的都是猜：
       BASE_SPEED 70 ≈ 9.2 cm/s → 5.5m 约 60 秒（线下的秒表值） */
#define BASE_SPEED        90     /* 循迹基础速度 */
#define LOOP_SPEED        70   /* 圆环里再慢一点 */

/* 选路偏转量：±1000 的 30% */
#define SELECT_TURN       300

/* 时间 */
#define START_MAX_MS      3000U   /* 起步直行保险：3 秒还没压到线也往下走 */
#define SELECT_MS         1200U   /* 选路偏转保持多久，现场调 */
#define LOST_MS           1500U   /* 循迹中丢线，让它自己找这么久；还找不到才当到洞口 */
#define TO_TUNNEL_MAX_MS  15000U  /* 到洞口兜底：15 秒还没到也当到了 */
#define TUNNEL_MM         800U    /* 圆环出口分叉 → 洞口的距离，现场拿尺子量 */
#define TOTAL_MAX_MS      60000U  /* 60 秒总超时，到点强制停 */

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint32_t    s_lost_ms   = 0U;      /* 开始丢线的时刻，0 = 现在没丢 */
static uint8_t     s_route     = 2U;      /* 视觉给的路线号 1/2/3 */
static uint8_t     s_fork_cleared = 0U;   /* 脚下那个分叉（起跑线/圆环入口/出口）已经过去 */
static uint8_t     s_seen_line    = 0U;   /* 已经见过线 */
static uint8_t     s_last_light = LIGHT_RED;   /* 上一帧灯色，用来抓"刚变绿"的那一刻 */
static uint32_t    s_odom_start = 0U;     /* 量洞口距离的起点里程 */

static void Enter(AutoState_t naijiang)
{
    s_state    = naijiang;
    s_state_ms = HAL_GetTick();  //时间戳
    s_lost_ms  = 0U;
    s_fork_cleared = 0U;
    s_seen_line    = 0U;
    s_odom_start   = 0U;
}

static uint32_t Elapsed(void)   //计算时间
{
    return HAL_GetTick() - s_state_ms;
}

/* 循迹：边走边摆头。
   base  = 走多快，turn = 车头往哪摆（来自 Track_Control，±1000）
   只有"走"要乘 BODY_DIR（车倒着跑）；摆头方向不受车头朝向影响，
   它只跟探头装法有关，那个符号在底盘任务里，这里不要碰。

   ★ 转弯自动减速：转向量越大，前进越慢。
     直线（turn≈0）保持原速；满舵时前进降到 40%。
     这样弯里车头拧得动、惯性小、出弯不容易冲出去。
     注意它不改变转弯半径（wz 是按前进速度算的，一起变小），
     只是让"转这段弧"花的时间更长，走得更稳。 */
static void Drive(int16_t base, int16_t turn)
{
    int16_t at = (turn < 0) ? (int16_t)(-turn) : turn;
    int16_t b  = (int16_t)((int32_t)base * (1000 - (at * 3) / 5) / 1000);

    Chassis_Drive((int16_t)(b * BODY_DIR), turn);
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

    /* ---------- 2. 选路：视觉给 1 就往左偏，3 往右偏，2 直行 ---------- */
    case AUTO_SELECT:
        if (s_route == 1U) {
            Drive(BASE_SPEED, -SELECT_TURN);   /* 车头往左 */
        } else if (s_route == 3U) {
            Drive(BASE_SPEED, +SELECT_TURN);   /* 车头往右 */
        } else {
            Drive(BASE_SPEED, 0);              /* 2 号：直着走 */
        }

        if (Elapsed() > SELECT_MS) {
            Enter(AUTO_TRACE1);                /* 偏完了，交回循迹 */
        }
        break;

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

        Drive(BASE_SPEED, (int16_t)Track_Control());

        /* 第一步：发车时探头正压在起跑线上，那是个横线，会被当成"分叉"。
           所以先等脚下这个分叉过去（Track_IsFork() 变 0），
           之后看到的分叉才是真的分叉。全程看传感器，不看时间。 */
        if (Track_IsFork() == 0U) {
            s_fork_cleared = 1U;
        }
        if ((s_fork_cleared != 0U) && (Track_ForkSeen() != 0U)) {
            Enter(AUTO_LOOP);       /* 分叉 = 圆环入口 */
            break;
        }

        /* 丢线：不要立刻停车。
           Track_Control() 在脱线时会保持上次的方向、还放大 1.5 倍，
           车会自己把线找回来。所以先让它找，丢够 LOST_MS 还找不到，
           才认"线到头了 = 到隧道口"。 */
        if (Track_IsLost() != 0U) {
            if (s_lost_ms == 0U) {
                s_lost_ms = HAL_GetTick();          /* 刚开始丢，记时刻 */
            } else if ((HAL_GetTick() - s_lost_ms) > LOST_MS) {
                Chassis_EStop();
                Vision_ResetLight();
                Enter(AUTO_WAIT_GREEN);
            }
        } else {
            s_lost_ms = 0U;                          /* 找回来了 */
        }
        break;

    /* ---------- 2. 圆环：一个进分叉，一个出分叉 ---------- */
    case AUTO_LOOP:
        Drive(LOOP_SPEED, (int16_t)Track_Control());

        /* 第一步：先把"进圈那个分叉"走完。
           刚进圈时车还压在入口分叉上，得等它过去，
           否则第一个看到的分叉就是入口自己，一进圈就退出来了。 */
        if (Track_IsFork() == 0U) {
            s_fork_cleared = 1U;
        }
        if (s_fork_cleared == 0U) {
            break;              /* 还在入口分叉上 */
        }

        /* 第二步：入口已经过去，再遇到确认的分叉就是出口 */
        if (Track_ForkSeen() != 0U) {
            Enter(AUTO_TO_TUNNEL);
        }
        break;

    /* ---------- 5. 循迹到隧道口 ---------- */
    case AUTO_TO_TUNNEL:
        Drive(BASE_SPEED, (int16_t)Track_Control());

        /* 线是从起点一直连到终点的，洞口没有任何"线断开"的特征，
           所以不判丢线、也不算距离 —— 等眼睛看到红绿灯就停车。
           红绿灯就挂在洞口，看到它 = 到洞口。 */
        if (Vision_LightSeen() != 0U) {
            Chassis_EStop();
            Vision_ResetLight();             /* 灯序从现在重新计时 */
            Enter(AUTO_WAIT_GREEN);
            break;
        }

        /* 兜底：视觉一直没报，别真的跑到 60 秒 */
        if (Elapsed() > TO_TUNNEL_MAX_MS) {
            Chassis_EStop();
            Vision_ResetLight();
            Enter(AUTO_WAIT_GREEN);
        }
        break;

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

    /* ---------- 9. 结束 ---------- */
    case AUTO_STOP:
    case AUTO_FAIL:
    default:
        Chassis_EStop();
        break;
    }
}