#include "auto_state.h"
#include "chassis_ctrl.h"
#include "track.h"
#include "main.h"
#include "vision_rx.h"
#include "arm_auto.h"
// 1 = 车摆场地右侧，0为左侧
#define FIELD_SIDE_RIGHT     1
#define MIRROR_DIR           ((FIELD_SIDE_RIGHT != 0) ? (-1) : (+1))
#define MIR(d)               ((d) * MIRROR_DIR)

//循迹
//基础速度。低于 100 buhui转！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！！
#define BASE_SPEED           260                        //满电时速度必须小于240（实测）
// 满舵时降速的千分比
#define TURN_SLOW_PERMILLE   300
/* ---- 选路（第一次五路全压） ---- */
//五路全压连续几帧才认，3 帧滤掉单帧抖动
#define SELECT_ALL_FRAMES    3
//认到之后先往前走多少帧，把横线走完再转
#define SELECT_EXTRA_FRAMES  55


    // 三条路线长度不同，所以各给一个数。单位 ms。
#define RING_TRIG_R1_MS      12500U            //mandian14300   没电15800
#define RING_TRIG_R2_MS      14300U           //满电13300
#define RING_TRIG_R3_MS      13500U

//* 旋转方向：三条路线共用 +1 / -1（会经过 MIR()，跟选路/汇合点同一套约定）。现在 -1：这是实测"+1 转反"之后翻过来的方向
#define RING_SPIN_DIR        (-1)

// 到点之后先停多久泄惯性再转
#define RING_SETTLE_MS       1000U
/* 找线超时：转了这么久还没压到线，就判定找不着，原路转回来正常走 */
#define RING_SEARCH_MS       500U

// 进环之后多久才让"红灯停"生效，ms。进环前不管红灯
#define RING_LIGHT_DELAY_MS  3000U

//（选路 / 汇合点共用）
/* 转的过程中"中间三路压线"连续几帧算找到线 */
#define TURN_FOUND_FRAMES    3
// 转之前静止多久
#define SPIN_STOP_MS         300

//终点
//进环之后五路全压连续几帧
#define GOAL_FRAMES          2
//进环之后多久才开始判终点
#define GOAL_ARM_MS          5000U
//终点等待时间
#define GOAL_WAIT_MS         1000U

// 保护性超时
#define START_MAX_MS         3000     /* 起步 3 秒还没压到线就往下走 */
#define VISION_WAIT_MAX_MS   10000    //等视觉要多久
#define TOTAL_MAX_MS         60000    /* 规则：60 秒总超时 */
#define BACK_MIN_REMAIN_MS   1000U    //放完积木后至少还剩这么久才循迹跑回去
#define ROUTE_DEFAULT        2        /* 没号码时走 2 号 */
#define ROUTE_MANUAL         2  /* 0 = 交回视觉；1/2/3 = 写死 */


/* ============================== 内部状态 ============================== */

static AutoState_t s_state    = AUTO_WAIT_START;
static uint32_t    s_state_ms = 0U;       //当前状态
static uint32_t    s_start_ms = 0U;        //总时间
static uint8_t     s_seen_line = 0U;      //五路压线标志
static uint8_t     s_route_fix = 0U;      //到底时记号

static int8_t      s_spin_dir  = 0;       // +1 / -1，进状态那一刻定下来 转的方向
/* 选路 */
static uint8_t     s_all_cnt   = 0U;               //五路全压连续帧数
static uint8_t     s_sel_extra = 0U;      // 认到之后往前送了几帧

/* 汇合点 */
/* ---- 圆环：进循迹时记一个时刻，到点强制转入环 ---- */
static uint8_t     s_t0_set    = 0U;      // 1 = 已经记下进入循迹的时刻
static uint32_t    s_t0_ms     = 0U;      /* 进入循迹那一刻，圆环的触发时间从这里算 */
static uint16_t    s_ring_spin_ph = 0U;   /* 找线时已经转过去的帧数，回退时按它转回来 */
static uint8_t     s_ring_back    = 0U;   /* 1 = 没找到线，正在原路转回来 */
static uint16_t    s_ring_back_ph = 0U;   /* 已经转回来的帧数 */
static uint8_t     s_ring_done    = 0U;   /* ★ 跨状态保留：1 = 已经强制进过环 */
static uint32_t    s_ring_done_ms = 0U;   /* 进环那一刻，用来延后红绿灯判定 */
/* 原地转（选路 / 圆环共用） */
static uint8_t     s_turn_clear = 0U;     /* 已经离开原来那条线 */
static uint8_t     s_mid_cnt    = 0U;     /* 中间三路压线连续帧数 */

/* 终点 */
static uint8_t     s_goal_cnt = 0U;
static uint8_t     s_fin_ph   = 0U;

// 函数工具

/* 注意：s_t0_set / s_ring_done 不在这里清，它们要跨状态保留 */
static void Enter(AutoState_t yrz)
{
    s_state    = yrz;
    s_state_ms = HAL_GetTick();

    s_seen_line  = 0U;
    s_all_cnt    = 0U;
    s_sel_extra  = 0U;
    s_turn_clear = 0U;
    s_mid_cnt    = 0U;
    s_goal_cnt   = 0U;
    s_fin_ph     = 0U;
    s_ring_spin_ph = 0U;
    s_ring_back    = 0U;
    s_ring_back_ph = 0U;
}

static uint32_t Elapsed(void)
{
    return HAL_GetTick() - s_state_ms;
}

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
        if (r != 0U) { s_route_fix = r; }
    }
    return (s_route_fix != 0U) ? s_route_fix : ROUTE_DEFAULT;
}

/* 三条路线各自一套"触发时间"。方向三条线一样，见 RING_SPIN_DIR */
static uint32_t Ring_TriggerMs(void)
{
    switch (Route_Fixed()) {
        case 1U:  return RING_TRIG_R1_MS;
        case 3U:  return RING_TRIG_R3_MS;
        default:  return RING_TRIG_R2_MS;
    }
}

/* 五路全压 */
static uint8_t AllBlack(void)
{
    return ((g_tr.s1 != 0U) && (g_tr.s2 != 0U) && (g_tr.s3 != 0U) &&
            (g_tr.s4 != 0U) && (g_tr.s5 != 0U)) ? 1U : 0U;
}

//开跑
static void Drive(int16_t base, int16_t turn)
{
    int16_t at = (turn < 0) ? (int16_t)(-turn) : turn;
    int16_t b  = (int16_t)((int32_t)base *
                           (1000 - (int32_t)at * TURN_SLOW_PERMILLE / 1000) / 1000);
    Chassis_Drive((int16_t)(b * -1), turn);
}


// 对外接口

void Auto_Start(void)
{
    Chassis_EStop();
    Track_Init();
    Vision_Init();

    s_start_ms  = HAL_GetTick();
    s_t0_set    = 0U;                 //圆环计时：下一圈重新读时刻
    s_t0_ms     = 0U;
    s_ring_done = 0U;
    s_ring_done_ms = 0U;
    Odom_Reset();                     //这是一个没有用的编码器

    s_route_fix = 0U;

    Enter(AUTO_WAIT_VISION);
}

void Auto_Abort(void)
{
    Chassis_EStop();
    g_arm_stop_ms = HAL_GetTick();
    Enter(AUTO_WAIT_START);
}

AutoState_t Auto_GetState(void)
{
    return s_state;
}


// 状态机

void Auto_Task(void)       //最高优先级
{
    Track_Read();

    //60 秒总超时：到点强制停
    if ((s_state != AUTO_WAIT_START) && (s_state != AUTO_STOP) &&
        (s_state != AUTO_FAIL) &&
        ((HAL_GetTick() - s_start_ms) >= TOTAL_MAX_MS)) {
        Chassis_EStop();
        Enter(AUTO_STOP);
        return;
    }

    switch (s_state) {
        case AUTO_WAIT_START:
            Chassis_EStop();      //封装了
            break;


        case AUTO_WAIT_VISION:
            Chassis_EStop();
            if (Route_Ready() != 0U) {
                s_route_fix = Route_Source();                 //锁存
                Enter(AUTO_START);
            } else if (Elapsed() > VISION_WAIT_MAX_MS) {
                Enter(AUTO_START);                            //最不希望触发的兜底
            }
            break;

            //起步
        case AUTO_START:
            Drive(BASE_SPEED, 0);
            if (Track_OnLineSeen() != 0U) { s_seen_line = 1U; }
            if ((s_seen_line != 0U) && (Track_IsFork() == 0U)) {
                Enter(AUTO_SELECT);
            } else if (Elapsed() > START_MAX_MS) {
                Enter(AUTO_SELECT);
            }
            break;

            //选路：五路全压
        case AUTO_SELECT:
            if (AllBlack() != 0U) {
                if (s_all_cnt < 255U) { s_all_cnt++; }
            } else if (s_all_cnt < SELECT_ALL_FRAMES) {
                s_all_cnt = 0U;
            }

            if (s_all_cnt >= SELECT_ALL_FRAMES) {
                //先把横线走完再转
                if (s_sel_extra < SELECT_EXTRA_FRAMES) {
                    s_sel_extra++;
                    Drive(BASE_SPEED, 0);
                    break;
                }

                if      (Route_Fixed() == 1U) { s_spin_dir = (int8_t)MIR(-1); }
                else if (Route_Fixed() == 3U) { s_spin_dir = (int8_t)MIR(+1); }
                else                          { s_spin_dir = 0; }   /* 2 号直行 */

                s_all_cnt = 0U;

                if (s_spin_dir != 0) {
                    Chassis_EStop();
                    Enter(AUTO_CORNER_TURN);
                } else {
                    Enter(AUTO_TRACE1);
                }
                break;
            }

            if (AllBlack() != 0U) {
                Drive(BASE_SPEED, 0);
            } else {
                Drive(BASE_SPEED, (int16_t)Track_Control());
            }
            break;

            //循迹一直跟线，中途处理汇合点、终点（直角不再特判）
        case AUTO_TRACE1:                               //先直行找到线
            if (s_seen_line == 0U) {
                Drive(BASE_SPEED, 0);
                if (Track_OnLineSeen() != 0U) { s_seen_line = 1U; }
                break;
            }
            //红绿灯

            if ((s_ring_done != 0U) &&
                ((HAL_GetTick() - s_ring_done_ms) > RING_LIGHT_DELAY_MS) &&
                (Vision_GetLight() == LIGHT_RED)) {
                Chassis_EStop();
                break;
            }


            //圆环

            if (s_t0_set == 0U) {
                s_t0_set = 1U;
                s_t0_ms  = HAL_GetTick();
            }

            if ((s_ring_done == 0U) &&
                ((HAL_GetTick() - s_t0_ms) >= Ring_TriggerMs())) {
                Enter(AUTO_LOOP);          //停车把惯性消掉
                break;
            }

            //终点判定

            if ((s_ring_done != 0U) &&
                ((HAL_GetTick() - s_ring_done_ms) > GOAL_ARM_MS)) {
                if (AllBlack() != 0U) {
                    if (s_goal_cnt < 255U) { s_goal_cnt++; }
                } else {
                    s_goal_cnt = 0U;
                }
                if (s_goal_cnt >= GOAL_FRAMES) {
                    s_goal_cnt = 0U;
                    Chassis_EStop();
                    Enter(AUTO_FINISH);
                    break;
                }
            }

            // 正常循
            if (Track_LostSeen() != 0U) {
                Drive(BASE_SPEED, 0);
            } else {
                Drive(BASE_SPEED, (int16_t)Track_Control());
            }
            break;

            // 圆环：到点之后先停一小会儿泄惯性 → 连续自转找线（中间三路压线就停）→ 交回循迹

            case AUTO_LOOP:
            {
                if (Elapsed() < RING_SETTLE_MS) {
                    Chassis_EStop();
                    break;
                }

                //连续自转找线（和选路同一招）
                if (s_ring_back == 0U) {
                    //每拍都给力，PID 不被清零。方向仍由 RING_SPIN_DIR 决定
                    Chassis_Drive(0, (int16_t)(MIR(RING_SPIN_DIR) * 1000));

                    // 转到中间三路压线就停
                    {
                        uint8_t mid = ((g_tr.s2 != 0U) || (g_tr.s3 != 0U) || (g_tr.s4 != 0U)) ? 1U : 0U;

                        if (mid == 0U) {
                            s_turn_clear = 1U;      /* 先离开原来那条线 */
                        }

                        if ((s_turn_clear != 0U) && (mid != 0U)) {
                            if (s_mid_cnt < 255U) { s_mid_cnt++; }
                        } else {
                            s_mid_cnt = 0U;
                        }
                    }

                    if (s_mid_cnt >= TURN_FOUND_FRAMES) {   //找到线，进环
                        Chassis_EStop();
                        s_ring_done    = 1U;
                        s_ring_done_ms = HAL_GetTick();
                        Enter(AUTO_TRACE1);
                        break;
                    }

                    s_ring_spin_ph++;                       //记下转过去多少帧，回退要用

                    /* 转了 RING_SEARCH_MS 还没看到线：放弃，准备原路转回来 */
                    if (Elapsed() >= (RING_SETTLE_MS + RING_SEARCH_MS)) {
                        Chassis_EStop();
                        s_ring_back    = 1U;
                        s_ring_back_ph = 0U;
                    }
                    break;
                }

                //按刚才转过去的帧数原路转回来
                if (s_ring_back_ph < s_ring_spin_ph) {
                    s_ring_back_ph++;
                    Chassis_Drive(0, (int16_t)(-MIR(RING_SPIN_DIR) * 1000));
                    break;
                }

                //s_ring_done=1，原地又转一次，来回死循环
                Chassis_EStop();
                s_ring_done    = 1U;
                s_ring_done_ms = HAL_GetTick();
                Enter(AUTO_TRACE1);
                break;
            }


    //原地转：转到中间三路压到线（选路、汇合点 3 号共用）
    case AUTO_CORNER_TURN:
        if (Elapsed() < SPIN_STOP_MS) {
            Chassis_EStop();
            break;
        }


        Chassis_Drive(0, (int16_t)(s_spin_dir * 1000));
        {
            uint8_t mid = ((g_tr.s2 != 0U) || (g_tr.s3 != 0U) || (g_tr.s4 != 0U)) ? 1U : 0U;

            if (mid == 0U) {
                s_turn_clear = 1U;
            }

           //到位
            if ((s_turn_clear != 0U) && (mid != 0U)) {
                if (s_mid_cnt < 255U) { s_mid_cnt++; }
            } else {
                s_mid_cnt = 0U;
            }
        }

        if (s_mid_cnt >= TURN_FOUND_FRAMES) {
            Chassis_EStop();
            Enter(AUTO_TRACE1);
        }
        break;

        case AUTO_FINISH:
            if (s_fin_ph == 1U) {
                if (g_arm_busy != 0U) { s_fin_ph = 2U; }
                break;
            }
            if (s_fin_ph == 2U) {
                if (g_arm_busy == 0U) {
                    if ((TOTAL_MAX_MS - (HAL_GetTick() - s_start_ms)) >= BACK_MIN_REMAIN_MS) {
                        Enter(AUTO_BACK);
                    } else {
                        Enter(AUTO_STOP);
                    }
                }
                break;
            }
            //本质复制粘贴了旋转找线12.14
            if (Elapsed() >= GOAL_WAIT_MS) {
                Chassis_Drive(0, (int16_t)(MIR(RING_SPIN_DIR) * 1000));
                {
                    uint8_t mid = ((g_tr.s1 !=0)||(g_tr.s2 != 0U) || (g_tr.s3 != 0U) || (g_tr.s4 != 0U)||(g_tr.s5!=0)) ? 1U : 0U;
                    uint8_t yrz = ((g_tr.s3 != 0U) && (g_tr.s1 == 0U) && (g_tr.s5 == 0U)) ? 1U : 0U;
                    if (mid == 0U) {
                        s_turn_clear = 1U;      //先离开原来那条线
                    }

                    if ((s_turn_clear != 0U) && (yrz != 0U)) {
                        if (s_mid_cnt < 255U) { s_mid_cnt++; }
                    } else {
                        s_mid_cnt = 0U;
                    }
                }

                if (s_mid_cnt >=3U ) {
                    Chassis_EStop();
                    g_arm_stop_ms = s_start_ms + TOTAL_MAX_MS;
                    g_arm_cmd = 1U;
                    s_fin_ph = 1U;
                    break;
                }
                if (Elapsed() >= (GOAL_WAIT_MS + 2000U)) {
                    Chassis_EStop();
                    Enter(AUTO_STOP);
                    break;
                }
            }
            break;

    case AUTO_BACK:
        if (Track_LostSeen() != 0U) {
            Drive(BASE_SPEED, 0);
        } else {
            Drive(BASE_SPEED, (int16_t)Track_Control());
        }
        break;

    case AUTO_STOP:

    case AUTO_FAIL:

    default:
        Chassis_EStop();
        break;
    }
}

