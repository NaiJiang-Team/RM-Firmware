#ifndef __BUS_SERVO_H
#define __BUS_SERVO_H

#include "main.h"

/* ---------- 五个可以改的数 ---------- */

/* 一条 {} 里最多叠加几个舵机（4 个舵机就填 4） */
#define BS_GROUP_MAX      4U

/* 一条命令最长多少字节（4 个舵机叠加 = 62 字节，留点余量） */
#define BS_BUF_SIZE       96U

/* 舵机能接受的脉宽范围，超出会被夹住 */
#define BS_PWM_MIN        500U
#define BS_PWM_MAX        2500U
#define BS_PWM_MID        1500U

/* 这条指令最多跑多少毫秒 */
#define BS_T_MAX          9999U

/* 255 是广播地址，所有舵机都听 */
#define BS_ID_ALL         255U

/* ---------- 一条命令的写法 ---------- */

/* 一个舵机的动作：几号、脉宽多少、用多少毫秒走到 */
typedef struct
{
    uint8_t  id;
    uint16_t pwm;
    uint16_t time_ms;
} BS_Cmd_t;

/* ---------- 函数 ---------- */

/* 把串口交给这个库（只调一次，放在 main 里） */
void     BS_Init(UART_HandleTypeDef *huart);

/* 一个舵机转到某个脉宽，time_ms 是"用多少毫秒走到"，填 0 = 最快 */
void     BS_Move(uint8_t id, uint16_t pwm, uint16_t time_ms);

/* 一个舵机转到某个角度（按 270 度算，0~270） */
void     BS_MoveDeg(uint8_t id, int16_t deg, uint16_t time_ms);

/* 松力：舵机断电一样，可以用手扳动 */
void     BS_Freeze(uint8_t id);

/* 恢复扭力：在当前位置锁住 */
void     BS_Hold(uint8_t id);

/* 停住：就停在当前位置，之后不会自己跑回原目标 */
void     BS_Stop(uint8_t id);

/* 设置工作模式（1~8，见手册第五章第 8 条） */
void     BS_SetMode(uint8_t id, uint8_t mode);

/* 改 ID（老 ID 改成新 ID），改的时候只接一个舵机 */
void     BS_SetID(uint8_t old_id, uint8_t new_id);

/* 多个舵机同时到：一条命令发出去，误差只有一个字节的时间 */
uint8_t  BS_MoveGroup(const BS_Cmd_t *list, uint8_t n);

/* 读当前脉宽（要接 RX 才能用），成功返回 1 */
uint8_t  BS_ReadPos(uint8_t id, uint16_t *pwm);

/* 角度和脉宽互转，270 度舵机 */
uint16_t BS_DegToPwm(int16_t deg);
int16_t  BS_PwmToDeg(uint16_t pwm);

#endif
