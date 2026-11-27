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
#define BASE_SPEED        75     /* 循迹基础速度：约 9.2 cm/s */
#define LOOP_SPEED        75    /* 圆环里再慢一点 */

/* 为什么从 90 降回 70：
   中间三路加权时，误差只有 ±0.5 和 ±1.0 两档，分辨率比 5 路粗一倍。
   要让 PD 有足够的迭代次数把误差修回来，每个控制周期（10ms）走过的
   距离必须远小于探头间距（20mm）：
       90 ≈ 11.8cm/s → 10ms 走 1.2mm，一个探头间距要 17 个周期
       70 ≈  9.2cm/s → 10ms 走 0.9mm，一个探头间距要 22 个周期
   降到 70 之后每个间距多 5 次修正机会，中间三路才"跟得准"。
   同时走完直角误判窗口（5mm）要 54ms，TR_SIDE_FRAMES 的 10 帧（100ms）
   依然能盖住，直角判据不受影响。 */

/* 选路偏转量：±1000 的 30% */
#define SELECT_TURN       300

/* ==================== 时间参数 ====================
   现在只测循迹，除了下面这三个流程节点，其余兜底全部去掉：
     距离兜底（TUNNEL_MM / s_odom_start）→ 已删
     到洞口超时（TO_TUNNEL_MAX_MS）      → 已删
     丢线停车（LOST_MS）                 → 已删
     直角转限时（CORNER_MAX_MS）         → 已删
   理由是：线都还走不好，这些兜底只会掩盖真正的问题。
   TOTAL_MAX_MS 留着，是比赛规则硬要求，也是防止车跑飞。 */
#define START_MAX_MS      3000U   /* 起步直行找线，3 秒还没压到线就往下走 */
#define SELECT_MS         1200U   /* 选路偏转保持多久 */
#define TOTAL_MAX_MS      60000U  /* 规则：60 秒总超时，到点强制停 */

/* ==================== 直角三步（全部按帧计，一拍 = 10ms）====================
   ① ALIGN：判定到直角后不马上转，先直着往前送。
      因为拐角那块黑很大，一判定就转的话，车是绕着"拐角外侧那个角点"转，
      转完车身就偏出去半个车长，落不到新线上。
      往前送，送到探头全白（=黑块已经过去，车身中心差不多压在拐点上），
      这时候转，转完才正好落在新线上。
      CORNER_ALIGN_FRAMES 是兜底：万一一直不全白，走这么远也必须转。
      按实测 70 指令 ≈ 9.2cm/s 折算，1cm ≈ 11 帧。

   ② TURN：原地转，**转到中间三路(s2/s3/s4)任意一路看见黑线就停**。
      不固定转 90° 了，因为有些弯不是直角，固定 90° 会转过头。
      用传感器收尾，弯是多少度就转多少度，自动适配。
      要求连续 3 帧看到，防止转的时候扫过旧线边缘、抖一下就误停。

   转完直接回 AUTO_TRACE1，不额外加"找线"状态 ——
   TRACE1 自己就有"没见过线就先直行找"的逻辑（s_seen_line == 0），
   转完 s_seen_line 被 Enter 清 0，它自然会先直行，压到线再接管。

   ⚠ 不要拿 wz 名字面值去推算时间。这车编码器每圈实际计数比代码里的
     1040 少，PID 看到的转速只有真实的一小部分，会一路加压直到电机饱和，
     所以"wz × 时间 = 角度"根本不成立。转多少度只有实测才知道。 */
#define CORNER_ALIGN_FRAMES  60U

/* 全白之后还要再往前送多少帧（让车身中心真正压到拐点上）。
   几何：探头在车尾（行进方向最前端），车长 13.3cm，所以探头到车身中心
   6.65cm。触发时探头正压在拐角黑块（线宽 2cm）上，探头走出这 2cm
   就变全白 —— 这时车身中心距离拐点还有 6.65 - 2 ≈ 4.65cm。
   "原地转"是绕车身中心转的，中心不在拐点上，转完就偏。
   所以全白之后再走 65 帧 ≈ 6cm，把中心送到拐点上，这时候转才准。
   9.2cm/s → 1cm ≈ 11 帧。 */
#define CORNER_EXTRA_FRAMES  10U

/* ==================== 内部状态 ==================== */

static AutoState_t s_state     = AUTO_WAIT_START;
static uint32_t    s_state_ms  = 0U;
static uint32_t    s_start_ms  = 0U;
static uint8_t     s_route     = 2U;      /* 视觉给的路线号 1/2/3 */
static uint8_t     s_fork_cleared = 0U;   /* 脚下那个分叉（起跑线/圆环入口/出口）已经过去 */
static uint8_t     s_seen_line    = 0U;   /* 已经见过线 */
static uint8_t     s_last_light = LIGHT_RED;   /* 上一帧灯色，用来抓"刚变绿"的那一刻 */
static int8_t      s_spin_dir  = 0;       /* 直角往哪边转：+1 / -1，触发那一刻定下来 */
static uint16_t    s_corner_ph = 0U;      /* 直角两步各自走到第几帧 */
static uint16_t    s_align_at  = 0U;      /* 走到全白时是第几帧，用来算"再送多远" */
static uint8_t     s_mid_cnt   = 0U;      /* 转的时候，中间三路连续看到线的帧数 */

static void Enter(AutoState_t naijiang)
{
    s_state    = naijiang;
    s_state_ms = HAL_GetTick();  //时间戳
    s_fork_cleared = 0U;
    s_seen_line    = 0U;
    s_last_light   = LIGHT_RED;   /* 换状态时把灯色记录复位，别拿上一个状态的 */
    s_corner_ph    = 0U;          /* 直角两步的帧计数，换状态从 0 开始 */
    s_align_at     = 0U;
    s_mid_cnt      = 0U;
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
      ② AUTO_CORNER_TURN   原地固定转 90°，转完直接回 AUTO_TRACE1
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

        /* ================= 以下全部关掉，现在只测循迹 =================
           圆环、到洞口、丢线停车 —— 这些都要等线走顺了再开。
           要把它们打开，把下面的 #if 0 改成 #if 1 即可，代码一行没删。 */
#if 0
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
           车会自己把线找回来。 */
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
#endif
        /* ================= 关掉的部分结束 ================= */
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

    /* ---------- 直角 ②：原地转，直到中间三路看到线 ---------- */
    case AUTO_CORNER_TURN:
        Chassis_Spin(s_spin_dir);

        /* 只有这一个退出条件：中间三路（s2/s3/s4）任意一路压到线。
           没有任何度数、没有任何时间上限 —— 弯是几度就转到几度。
           要求连续 3 帧，防止转的过程中扫过旧线边缘、抖一下就误停。 */
        if ((g_tr.s2 != 0U) || (g_tr.s3 != 0U) || (g_tr.s4 != 0U)) {
            if (s_mid_cnt < 255U) { s_mid_cnt++; }
        } else {
            s_mid_cnt = 0U;
        }

        if (s_mid_cnt >= 3U) {
            Chassis_EStop();
            Enter(AUTO_TRACE1);       /* 对准了，交回循迹 */
        }
        break;

    /* ============================================================
       圆环 → 到洞口 → 等绿灯 → 二段循迹  全部关掉
       现在线都还走不好，这些先不跑。
       要恢复：把下面的 #if 0 改成 #if 1，代码一行没删。
       ============================================================ */
#if 0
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
#endif
    /* ==================== 关掉的部分结束 ==================== */

    /* ---------- 9. 结束 ---------- */
    case AUTO_STOP:
    case AUTO_FAIL:
    default:
        Chassis_EStop();
        break;
    }
}