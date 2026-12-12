//
// Created by QQZZ on 2026/11/17.
//


#include <math.h>
#include <stdlib.h>

#include "cmsis_os.h"
#include "tim.h"
#include "pid.h"
#include "rc_rx.h"
#include "chassis_mecanum.h"
#include "auto_state.h"
#include "vision_rx.h"




extern osMessageQueueId_t RC_Queue;

/* 自转"间歇"参数：每 SPIN_CYCLE 拍里，前 SPIN_ON 拍给转速，其余拍停。
   3/2 = 平均 2/3 速（现在）；3/1 = 1/3 速（很慢）；2/1 = 1/2 速。
   每拍 10ms，停的那一拍感觉不到，但整体会明显变慢。 */
#define SPIN_CYCLE   3U
#define SPIN_ON      2U

/* 自动模式的目标指令，-1000 ~ +1000，和摇杆同一量纲 */
static int16_t s_auto_forward = 0;   /* 走多快 */
static int16_t s_auto_turn    = 0;   /* 摆头：正负号决定往哪边摆 */
static int16_t s_auto_spin    = 0;   /* 0 = 正常走，±1 = 原地自转 */
static uint8_t s_spin_ph      = 0U;  /* 间歇自转的相位，0 ~ SPIN_CYCLE-1 */
static uint8_t s_auto_mode    = 0U;  /* 1 = 自动，0 = 手动 */

//循迹调用
void Chassis_Drive(int16_t forward, int16_t turn)
{
    s_auto_forward = forward;
    s_auto_turn    = turn;
    s_auto_spin    = 0;              /* 恢复正常走法 */
    s_spin_ph      = 0U;             /* 退出自转，间歇相位清零 */
}

/* 原地自转：前进量清 0，四个轮子左右两组反着转 */
void Chassis_Spin(int16_t dir)
{
    s_auto_forward = 0;
    s_auto_turn    = 0;
    s_auto_spin    = (dir > 0) ? 1 : -1;
}

void Chassis_EStop(void)
{
    s_auto_forward = 0;
    s_auto_turn    = 0;
    s_auto_spin    = 0;
    s_spin_ph      = 0U;
}
//将接收到的摇杆数据具体转换成前后左右四个方向(注：目前只有四个平移方向 不存在‘左前’这种组合移动反向)
static void chassis_mix(int16_t forward,int16_t right,
    float target_rpm[4]) {
    if (abs(forward) >= abs(right)) {
        right = 0;
    }else {
        forward = 0;
    }
    float right_mps = right / 1000.0f * TARGET_SPEED_MPS_MAX;
    float forward_mps = forward / 1000.0f* TARGET_SPEED_MPS_MAX;
    Mecanum_Calculate(right_mps,forward_mps,0.0f,target_rpm);
}

void StartChassisCtrlTask(void *argument) {
    /* USER CODE BEGIN StartChassisCtrlTask */
    RC_Frame_t frame = {0};
    uint32_t last_frame_ms = 0U;

    const uint32_t channels[] = {
        TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_4, TIM_CHANNEL_3
      };
    const unsigned motor_count = sizeof channels / sizeof channels[0];
    /*定义数组来控制四个电机方向*/
    GPIO_TypeDef *const dir_ports[] = {GPIOA, GPIOB, GPIOB, GPIOA};
    const uint16_t dir_pins[] = {
        GPIO_PIN_3, GPIO_PIN_1,
        GPIO_PIN_9, GPIO_PIN_12
    };
    const float full_stick_rpm = TARGET_SPEED_MPS_MAX * 60.0f /  //最大转速
        (2.0f * PI * WHEEL_RADIUS);

    for (unsigned i = 0; i < motor_count; ++i) { // 四路PWM初始化
        __HAL_TIM_SET_COMPARE(&htim1, channels[i], 0);
        if (HAL_TIM_PWM_Start(&htim1, channels[i]) != HAL_OK) {
            Error_Handler();
        }
    }

    float target_rpm[4] = {0};
    /*PID初始化*/
    TIM_HandleTypeDef *const encoders[4] = {&htim2, &htim3, &htim4, &htim8};

    const float fkp[4] = { KP1, KP2, KP3, KP4 };
    const float fki[4] = { KI1, KI2, KI3, KI4 };
    const float fkd[4] = { KD1, KD2, KD3, KD4 };
    const float rkp[4] = { RKP1, RKP2, RKP3, RKP4 };
    const float rki[4] = { RKI1, RKI2, RKI3, RKI4 };
    const float rkd[4] = { RKD1, RKD2, RKD3, RKD4 };

    PID_t speed_pid[4];
    uint16_t prev_count[4];

    for (unsigned i = 0; i < motor_count; ++i) {
        if (HAL_TIM_Encoder_Start(encoders[i], TIM_CHANNEL_ALL) != HAL_OK) {
            Error_Handler();
        }
        prev_count[i] = (uint16_t)__HAL_TIM_GET_COUNTER(encoders[i]);
    }

    PID_Init(&speed_pid[0],KP1,KI1 ,KD1 ,MAX_OUTPUT,MAX_INTE);
    PID_Init(&speed_pid[1],KP2,KI2 ,KD2 ,MAX_OUTPUT,MAX_INTE);
    PID_Init(&speed_pid[2],KP3,KI3 ,KD3 ,MAX_OUTPUT,MAX_INTE);
    PID_Init(&speed_pid[3],KP4,KI4 ,KD4 ,MAX_OUTPUT,MAX_INTE);


    uint32_t prev_sample_ms = HAL_GetTick();

    osDelay(500U);

    const uint32_t pwm_counts = 3600U; //pwm一次计数

    for (;;) {
        Vision_Poll();
        while (osMessageQueueGet(RC_Queue, &frame, NULL, 0U) == osOK) {
            last_frame_ms = HAL_GetTick();
            /* ↓↓↓ 新增：判断有没有按 L ↓↓↓ */
            if ((frame.pressed & RC_KEY_DOWN) != 0U) {
                s_auto_mode = (s_auto_mode != 0U) ? 0U : 1U;
                if (s_auto_mode != 0U) {
                    Auto_Start();
                } else {
                    Auto_Abort();      /* 内部会 Chassis_EStop() */
                }
            }

        }
        if ((s_auto_mode != 0U) &&
            ((HAL_GetTick() - last_frame_ms) > 2000U)) {
            s_auto_mode = 0U;
            Auto_Abort();
        }
        int16_t forward = 0;
        int16_t right = 0;
        uint16_t turn_keys = 0U;
        float wz = 0.0f;

        if (s_auto_mode != 0U) {
            /* 自动模式：摇杆、A/D 全部屏蔽，只吃状态机给的量。
               turn 走自转（摆头），right 走横移（只在对位时非 0）。

               摆头量换算：wz = turn量 × 前进速度 × 10
               转向半径 r = 1/10 = 10cm，只由这个系数决定。

               为什么加到这里：急弯拐不过去 = 半径比赛道拐角还大。
               麦轮的半径只能靠这个系数收，没有别的旋钮。

               代价（麦轮的物理限制）：
                 k = 半车长+半车宽 = 0.1655
                 系数 6  → 内侧轮刚好停转，半径 16.5cm，最不打滑
                 系数 8  → 内侧反转 1/3，半径 12.5cm
                 系数 10 → 内侧反转 2/3，半径 10cm，开始滑 ← 现在
                 系数 12 → 内侧反转 ≈ 前进量，严重打滑，车原地抖
               再上就要牺牲抓地了。10 是"能过弯"和"不打滑"的临界。
               前面的负号管方向：车朝线的反方向摆就把负号删掉。 */
            {
                if (s_auto_spin != 0) {
                    /* 原地自转：vy = 0，只给 wz。
                       左前/左后 = -k·wz，右前/右后 = +k·wz，
                       左右两组反着转，绕车身中心转。

                       ★ 为什么要"间歇转"而不是把 wz 调小：
                         反转侧占空比 = ratio × BACK_MAX(1100)，
                         而 BACK_MAX 只有 FRONT_MAX(2800) 的 39%。
                         wz 一低于 1.2，反转侧就掉到 13~14%，正好在直流
                         电机死区（15~20%）里 —— 左半边两个轮子直接不动，
                         变成"只有一边转"，车不转只会往前蹭。
                       所以保持 wz=1.2 的力度（两边都有劲），
                       靠"每 3 拍转 2 拍"把平均速度降到 2/3。
                       每拍 10ms，停的那一拍只有 10ms，感觉不到顿挫。

                       想更慢：SPIN_ON 改 1（平均 1/3 速）。
                       想恢复全速：SPIN_ON 改 3 或 SPIN_CYCLE 改 1。 */
                    s_spin_ph++;
                    if (s_spin_ph >= SPIN_CYCLE) { s_spin_ph = 0U; }

                    if (s_spin_ph < SPIN_ON) {
                        Mecanum_Calculate(0.0f,
                                          0.0f,
                                          -(float)s_auto_spin * 1.2f,
                                          target_rpm);
                    } else {
                        /* 停顿拍：目标转速全 0，PID 把 PWM 收到 0 */
                        Mecanum_Calculate(0.0f, 0.0f, 0.0f, target_rpm);
                    }
                } else {
                    float vy = s_auto_forward / 1000.0f * 0.5f;

                    Mecanum_Calculate(0.0f,
                                      vy,
                                      -(float)s_auto_turn / 1000.0f * fabsf(vy) * 10.0f,
                                      target_rpm);
                }
            }
        } else {
            if (frame.online &&
            HAL_GetTick() - last_frame_ms < RC_TIMEOUT_MS) {
                forward =-frame.axis[1];  // 这一路是前后
                right   = frame.axis[0];  // 这一路是左右
                turn_keys = frame.keys & (RC_KEY_A | RC_KEY_D); // 检测按键A || D
            }
            if (turn_keys == 0U) {
                chassis_mix(forward, right, target_rpm);
            }else {
                wz = 0.0f; //先设为0.0 后面检测到按下哪个按键就向哪边 都按下就不转
                if (turn_keys == RC_KEY_A) {
                    wz = TURN_WZ;
                }
                else if (turn_keys == RC_KEY_D) {
                    wz = -TURN_WZ;
                }
                Mecanum_Calculate(0.0f, 0.0f, wz, target_rpm);
            }

        }


        uint32_t now_ms = HAL_GetTick();
        uint32_t elapsed_ms = now_ms - prev_sample_ms;
        if (elapsed_ms == 0U) {
            osDelay(1U);
            continue;
        }
        prev_sample_ms = now_ms;
        float dt = elapsed_ms * 0.001f;


        for (unsigned i = 0; i < motor_count; ++i) {
            //读编码器差值来计算速度
            uint16_t count = (uint16_t)__HAL_TIM_GET_COUNTER(encoders[i]);
            int16_t delta = (int16_t)(uint16_t)(count - prev_count[i]);
            prev_count[i] = count;

            const float counts_per_rev = 1040.0f;
            float actual_rpm = fabsf((float)delta) * 60.0f / (counts_per_rev * dt);

            float ratio = target_rpm[i] / full_stick_rpm; // ratio:摇杆推的幅度 矢量 正负表示不同方向 归中为0 推满为1
            float magnitude = fminf(fabsf(ratio), 1.0f); //确保<=1.0 用于后面计算

            /*宏定义：电机正转最大占空比和反转最大占空比
             *因为电机对正反转的占空比敏感度差别很大（反转40%≈正转80%） 所以需要单独设置*/
            float pwm_limit = (ratio < 0.0f) ? BACK_MAX : FRONT_MAX; //上限
            float pwm_ff = (ratio < 0.0f) ? BACK_FF: FRONT_FF; //前馈
            uint32_t drive_ticks = 0U;

            uint8_t rev = (ratio < 0.0f) ? 1U : 0U;
            speed_pid[i].kp = rev ? rkp[i] : fkp[i];
            speed_pid[i].ki = rev ? rki[i] : fki[i];
            speed_pid[i].kd = rev ? rkd[i] : fkd[i]; //根据正反转切换两套不同的pid


            if (magnitude > 0.0f) {
                speed_pid[i].target = magnitude * TARGET_SPEED_RPM_MAX;
                speed_pid[i].feedback = actual_rpm;

                float pwm = magnitude * pwm_ff + PID_Calc(&speed_pid[i], dt);
                drive_ticks = (uint32_t)fminf(fmaxf(pwm, 0.0f), pwm_limit);
            } else {
                PID_Reset(&speed_pid[i]);
            }

            GPIO_PinState direction = GPIO_PIN_RESET;
            uint32_t compare = drive_ticks; //正转的轮子可以直接赋值

            if (ratio < 0.0f && drive_ticks > 0U) { //要反转的轮子 发送pwm前先进行一次换算
                direction = GPIO_PIN_SET;
                compare = pwm_counts - drive_ticks;
            }

            HAL_GPIO_WritePin(dir_ports[i], dir_pins[i], direction);
            __HAL_TIM_SET_COMPARE(&htim1, channels[i], compare);
        }

        /* ↓↓↓ 新增：状态机跟底盘同一个 10ms 节拍，放在一拍的最后推进 ↓↓↓ */
        if (s_auto_mode != 0U) { Auto_Task(); }   /* 只写 s_auto_*，下一拍 139 行读走 */
        /* ↑↑↑ 新增结束 ↑↑↑ */

        osDelay(10U);
    }
    /* USER CODE END StartChassisCtrlTask */
}