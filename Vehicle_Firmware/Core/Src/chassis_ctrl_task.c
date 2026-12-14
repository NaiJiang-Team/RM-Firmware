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
#include "music.h"




extern osMessageQueueId_t RC_Queue;
#define SPIN_CYCLE   5U
#define SPIN_ON      1U
#define SPIN_BOOT    8U

#define SPIN_BOOT_WZ 2.4f
#define SPIN_RUN_WZ  2.0f

//循迹现在的做法：力度固定 TURN_WZ_RUN（反转侧占空比 21.5%，刚过死区），强弱靠"每 TURN_DUTY_CYCLE 拍里给几拍"来调。每一拍的瞬时力度都够，平均强度又能做得很小 —— 死区被绕开。

#define TURN_WZ_RUN      2.0f
#define TURN_DUTY_CYCLE  10U

//* 自动模式的目标指令，-1000 ~ +1000，和摇杆同一量纲
static int16_t s_auto_forward = 0;   //走多快
static int16_t s_auto_turn    = 0;   //摆头：正负号决定往哪边摆
static int16_t s_auto_spin    = 0;   //0 = 正常走，±1 = 原地自转
static uint8_t s_spin_ph      = 0U;  //间歇自转的相位，0 ~ SPIN_CYCLE-1
static uint8_t s_spin_boot    = 0U;  //起转冲刺还剩几拍（< SPIN_BOOT 时全速）
static uint8_t s_turn_ph      = 0U;  //循迹转向的占空比相位，0 ~ TURN_DUTY_CYCLE-1
static volatile uint8_t s_auto_mode = 0U;  //1 = 自动，0 = 手动

//循迹调用
static volatile int32_t s_odom_cnt = 0 ; //编码器被我写死，只在汇合点进行清零调用

void Chassis_Drive(int16_t forward, int16_t turn)
{
    s_auto_forward = forward;
    s_auto_turn    = turn;
    s_auto_spin    = 0;              //恢复正常走法
    s_spin_ph      = 0U;             //退出自转，间歇相位清零
    s_spin_boot    = 0U;             //下次自转重新冲刺
}

//原地自转：前进量清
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
    s_spin_boot    = 0U;
}


void Odom_Reset(void) {
    s_odom_cnt = 0;
}

float Odom_GetMM(void) {
    return -(float)s_odom_cnt * 0.0384408f;  //我们循迹倒着走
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
            //新增：判断有没有按 L
            if ((frame.pressed & RC_KEY_DOWN) != 0U) {
                s_auto_mode = (s_auto_mode != 0U) ? 0U : 1U;
                if (s_auto_mode != 0U) {
                    Auto_Start();
                } else {
                    Auto_Abort();      /* 内部会 Chassis_EStop() */
                }
            }

            if ((frame.pressed & RC_KEY_5) != 0U) {
                if (s_auto_mode == 0U) {
                    if (g_music_on == 0U) {
                        g_music_on = 1U;
                        g_music_track = 1U;
                    } else if (g_music_track != 0U) {
                        g_music_track = 0U;
                    } else {
                        g_music_on = 0U;
                    }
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
            {
                if (s_auto_spin != 0) {
                    s_spin_ph++;
                    if (s_spin_ph >= SPIN_CYCLE) { s_spin_ph = 0U; }
                    if ((s_spin_boot < SPIN_BOOT) || (s_spin_ph < SPIN_ON)) {
                        float spin_wz = (s_spin_boot < SPIN_BOOT) ? SPIN_BOOT_WZ : SPIN_RUN_WZ;

                        if (s_spin_boot < SPIN_BOOT) { s_spin_boot++; }

                        Mecanum_Calculate(0.0f,
                                          0.0f,
                                          -(float)s_auto_spin * spin_wz,
                                          target_rpm);
                    } else {
                        Mecanum_Calculate(0.0f, 0.0f, 0.0f, target_rpm);
                    }
                } else {
                    float vy = s_auto_forward / 1000.0f * 0.5f;
                    wz = 0.0f;                          /* 沿用外层那个 wz */

                    /* 转向 = 固定力度 + 占空比（详见文件顶部 TURN_* 的说明）。
                       符号沿用原来的约定：turn > 0 → wz < 0 → 左侧快、右侧慢 → 车头右摆。 */
                    s_turn_ph++;
                    if (s_turn_ph >= TURN_DUTY_CYCLE) { s_turn_ph = 0U; }

                    if (s_auto_turn != 0) {
                        int16_t at = (s_auto_turn > 0) ? s_auto_turn : (int16_t)(-s_auto_turn);
                        uint8_t duty = TURN_DUTY_CYCLE;      /* 满舵：每拍都给 */

                        if      (at >= 800) { duty = TURN_DUTY_CYCLE; }
                        else if (at >= 500) { duty = (uint8_t)(TURN_DUTY_CYCLE * 6U / 10U); }
                        else if (at >= 250) { duty = (uint8_t)(TURN_DUTY_CYCLE * 3U / 10U); }
                        else                { duty = (uint8_t)(TURN_DUTY_CYCLE * 1U / 10U); }

                        /* 只在占空比窗口内给力。窗口外的几拍 wz 保持 0，
                           但 vy 一直不退，所以四个轮子的目标都不是 0，
                           PID 不会因为 magnitude==0 被 Reset —— 断续不会打断积分。 */
                        if (s_turn_ph < duty) {
                            wz = (s_auto_turn > 0) ? (-TURN_WZ_RUN) : (+TURN_WZ_RUN);
                        }
                    }

                    Mecanum_Calculate(0.0f, vy, wz, target_rpm);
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
            s_odom_cnt +=(int32_t)delta;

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

uint8_t Chassis_IsAuto(void)
{
    return s_auto_mode;
}
