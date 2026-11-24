#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "vision_simulation.h"
#include "main.h"

/* ==================== 可调参数，现场改这里 ==================== */

/* 车身朝向：-1 = 车倒着跑（车头朝地图外，车尾朝赛道） */
#define BODY_DIR          (-1)

/* 速度，行进坐标系，-1000~+1000 */
#define BASE_SPEED        600     /* 循迹基础速度 */
#define LOOP_SPEED        420     /* 圆环里减速到 70% */
#define TUNNEL_SPEED      600     /* 过隧道速度：必须在绿灯+黄灯窗口内走完 */

/* 转向到横向的换算：横向阻力大，turn 要打折 */
#define RIGHT_GAIN        0.55f

/* 时间/次数 */
#define GOTO_LINE_MS      3000U   /* 开环对位最长时间 */
#define GOTO_MIN_MS        800U   /* 对位开始后 0.8 秒内不判断"看见线" */
#define GOTO_DRIFT        300     /* 对位时的前进量 */
#define GOTO_SIDE         350     /* 对位时的横移量 */
#define FORK_FRAMES       3U      /* 分叉连续 3 帧才算 */
#define LOST_FRAMES       5U      /* 丢线连续 5 帧才算（洞口判断） */
#define TRACE1_START_MS   2000U   /* TRACE1 开始后 2 秒内不查分叉 */
#define TRACE1_MAX_MS     30000U  /* TRACE1 兜底超时 */
#define TRACE_LOST_FAIL   200U    /* TRACE1 连续丢线 200 帧(2秒) = 脱轨 */
#define LOOP_MASK_MS      11000U  /* 圆环屏蔽时间 = 绕一圈实测 - 1 秒 */
#define LOOP_MAX_MS       20000U  /* 圆环兜底超时 */
#define TO_TUNNEL_MAX_MS  15000U  /* 到洞口兜底：15 秒没丢线也当到洞口 */
#define TUNNEL_MM         550U    /* 洞 300 + 车长 250 */
#define TUNNEL_TIMEOUT_MS 4000U   /* 过隧道时间兜底 */
#define TRACE2_MM         800U    /* 第二段距离，现场量 */
#define TRACE2_BLIND_FRAMES 50U   /* 出隧道后最多 0.5 秒没见到线就强行循迹 */
#define TOTAL_MAX_MS      60000U  /* 60 秒总超时，到点强制停 */

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint8_t     s_route     = 2U;
static uint8_t     s_fork_cnt  = 0U;
static uint8_t     s_lost_cnt  = 0U;
static uint8_t     s_last_light = LIGHT_RED;   /* 上一帧灯色，用来抓"刚变绿"的那一刻 */

static void Enter(AutoState_t naijiang)
{
    s_state    = naijiang;
    s_state_ms = HAL_GetTick();  //时间戳
    s_fork_cnt = 0U;
    s_lost_cnt = 0U;
}

static uint32_t Elapsed(void)   //计算时间
{
    return HAL_GetTick() - s_state_ms;
}

/* 行进坐标系 → 车体坐标系，倒着跑的核心 */
static void Drive(int16_t base, int16_t turn)
{
    int16_t right = (int16_t)((float)turn * RIGHT_GAIN);

    Chassis_Drive((int16_t)(base  * BODY_DIR),
                  (int16_t)(right * BODY_DIR));
}

/* ==================== 对外接口 ==================== */

void Auto_Start(void)
{
    Chassis_EStop();
    Track_Init();
    Vision_Init();

    s_route    = Vision_GetRoute();
    s_start_ms = HAL_GetTick();

    Enter(AUTO_GET_ROUTE);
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

    /* ---------- 1. 拿路线号 ---------- */
    case AUTO_GET_ROUTE:
        if (Vision_RouteReady() != 0U) {
            s_route = Vision_GetRoute();
            Enter(AUTO_GOTO_LINE);
        } else if (Elapsed() > 2000U) {
            Enter(AUTO_FAIL);
        }
        break;

    /* ---------- 2. 开环对位：按路线号横移 ----------
       路线号只在这里用一次，之后再也不看它 */
    case AUTO_GOTO_LINE:
        if (s_route == 1U) {
            Drive(GOTO_DRIFT, +GOTO_SIDE);
        } else if (s_route == 3U) {
            Drive(GOTO_DRIFT, -GOTO_SIDE);
        } else {
            Drive(GOTO_DRIFT, 0);
        }

        /* 前 GOTO_MIN_MS 内不判断"看见线"。
           起点那块地上本来就可能压着起跑线，
           如果不屏蔽，一进这个状态就立刻跳走，横移一步都没做，
           路线 1/3 就选错了 —— 第一段 4 分直接没了。 */
        if (Elapsed() < GOTO_MIN_MS) {
            break;
        }

        if (Track_IsOnLine() != 0U) {
            Chassis_EStop();
            Enter(AUTO_TRACE1);
        } else if (Elapsed() > GOTO_LINE_MS) {
            Enter(AUTO_TRACE1);       /* 没看到线也往前走，别卡死 */
        }
        break;

    /* ---------- 3. 第一段循迹 ---------- */
    case AUTO_TRACE1:
        Drive(BASE_SPEED, (int16_t)Track_Control());

        /* 分叉检测（开始 2 秒内不查，避开起步抖动） */
        if (Elapsed() > TRACE1_START_MS) {
            if (Track_IsFork() != 0U) { s_fork_cnt++; }
            else                      { s_fork_cnt = 0U; }

            if (s_fork_cnt >= FORK_FRAMES) {
                Enter(AUTO_LOOP);
                break;
            }
        }

        /* 兜底：太久了还没分叉，直接往下走 */
        if (Elapsed() > TRACE1_MAX_MS) {
            Enter(AUTO_TO_TUNNEL);
            break;
        }

        /* 真脱轨才停 */
        if (Track_IsLost() != 0U) { s_lost_cnt++; }
        else                      { s_lost_cnt = 0U; }

        if (s_lost_cnt > TRACE_LOST_FAIL) {
            Enter(AUTO_FAIL);
        }
        break;

    /* ---------- 4. 圆环：绕一圈 ---------- */
    case AUTO_LOOP:
        Drive(LOOP_SPEED, (int16_t)Track_Control());

        /* 兜底超时 */
        if (Elapsed() > LOOP_MAX_MS) {
            Enter(AUTO_TO_TUNNEL);
            break;
        }

        /* 先屏蔽 LOOP_MASK_MS，防止进圈瞬间就误判出口 */
        if (Elapsed() < LOOP_MASK_MS) {
            break;
        }

        if (Track_IsFork() != 0U) { s_fork_cnt++; }
        else                      { s_fork_cnt = 0U; }

        if (s_fork_cnt >= FORK_FRAMES) {
            Enter(AUTO_TO_TUNNEL);
        }
        break;

    /* ---------- 5. 循迹到隧道口 ---------- */
    case AUTO_TO_TUNNEL:
        Drive(BASE_SPEED, (int16_t)Track_Control());

        if (Track_IsLost() != 0U) { s_lost_cnt++; }
        else                      { s_lost_cnt = 0U; }

        if (s_lost_cnt >= LOST_FRAMES) {     /* 洞口前没线了 */
            Chassis_EStop();
            Vision_ResetLight();             /* 仅模拟版需要，见下方说明 */
            Enter(AUTO_WAIT_GREEN);
            break;
        }

        /* 兜底：如果一直能看到线（隧道口前那段黑线没断、或者根本
           没走到洞口），这个状态会永远卡住，一直跑到 60 秒总超时。
           所以给一个 15 秒上限，到点就当成"到洞口了"停车等灯。 */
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
               绿灯只有 3~5 秒，过隧道 460mm 在 TUNNEL_SPEED=550
               下要 3.1 秒。如果等绿灯亮了 3 秒才走，还没进洞就变红，
               按规则"未完全进入隧道前变为红灯则不得分"，这 4 分直接没。
               所以看到"上一帧不是绿、这一帧是绿"才启动。 */
            if ((light == LIGHT_GREEN) && (s_last_light != LIGHT_GREEN)) {
                CHASSIS_ODOM_CLEAR();
                Enter(AUTO_PASS_TUNNEL);
            }
            s_last_light = light;
        }
        break;

    /* ---------- 7. 过隧道：关循迹，编码器定距 ---------- */
    case AUTO_PASS_TUNNEL:
        Drive(TUNNEL_SPEED, 0);          /* 不用 PID，直着走 */

        if (g_odom_mm >= TUNNEL_MM) {
            Chassis_EStop();
            CHASSIS_ODOM_CLEAR();
            Enter(AUTO_TRACE2);
        } else if (Elapsed() > TUNNEL_TIMEOUT_MS) {
            Chassis_EStop();
            CHASSIS_ODOM_CLEAR();
            Enter(AUTO_TRACE2);          /* 编码器卡住也要往下走 */
        }
        break;

    /* ---------- 8. 第二段循迹 ---------- */
    case AUTO_TRACE2:
        /* 刚从隧道出来时传感器还没看到线。这时候如果直接用
           Track_Control()，它返回的是"隧道前最后一个误差"，
           车会斜着冲出去。所以先直行，看到线才开始循迹。 */
        if (Track_IsOnLine() != 0U) {
            s_lost_cnt = 0U;                        /* 见到线，清掉未上线计数 */
            Drive(BASE_SPEED, (int16_t)Track_Control());
        } else if (s_lost_cnt < TRACE2_BLIND_FRAMES) {
            s_lost_cnt++;                           /* 还没看到线，先直行 */
            Drive(BASE_SPEED, 0);
        } else {
            Drive(BASE_SPEED, (int16_t)Track_Control());   /* 太久没线，正常循迹兜底 */
        }

        if (g_odom_mm >= TRACE2_MM) {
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