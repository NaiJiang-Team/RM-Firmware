/**
* @file    rc_rx.h
 * @brief   遥控器接收库：串口字节 -> 一行文字 -> RC_Frame_t
 */

#ifndef RC_RX_H
#define RC_RX_H

#include <stdint.h>
#include "usart.h"

/* 一行最长多少字符。一帧最多约 31 字节，48 够用 */
#define RC_LINE_MAX        48U

/* 多久没收到帧算掉线，单位 ms。发送端 200ms 一帧，600 = 丢了 3 帧 ,想要多少自己填*/
#define RC_TIMEOUT_MS      600U

/* 摇杆死区：离中位这么多格以内都算"没动" ，我查0到4095，中位2048，在这个范围内都记作在原位置，带正负计算不加U了，会报错*/
#define RC_DEADZONE        300



/* ==================== 放进队列里的结构体 ==================== */

typedef struct {
 uint16_t keys;       //* 此处用于按住前景之类
 uint16_t pressed;    //* 用于一次切换状态
 uint16_t ch[4];      /* 4 路摇杆原始值，0~4095 */
 int16_t  axis[4];    /* 4 路摇杆换算值，-1000~+1000，中间是 0 */
 uint8_t  online;     /* 1 = 遥控器在线，0 = 掉线 */
} RC_Frame_t;




/* ==================== 键位（一个键一位） ==================== */

#define RC_KEY_A        ((uint16_t)(1U << 0))   /* A *///等价2……0次方
#define RC_KEY_D        ((uint16_t)(1U << 1))   /* D */
#define RC_KEY_S        ((uint16_t)(1U << 2))   /* S */
#define RC_KEY_W        ((uint16_t)(1U << 3))   /* W */
#define RC_KEY_UP       ((uint16_t)(1U << 4))   /* 摇杆上 u */
#define RC_KEY_DOWN     ((uint16_t)(1U << 5))   /* 摇杆下 d */
#define RC_KEY_LEFT     ((uint16_t)(1U << 6))   /* 摇杆左 l */
#define RC_KEY_RIGHT    ((uint16_t)(1U << 7))   /* 摇杆右 r */
#define RC_KEY_R        ((uint16_t)(1U << 8))   /* R（大写） */
#define RC_KEY_L        ((uint16_t)(1U << 9))   /* L（大写） */
#define RC_KEY_1        ((uint16_t)(1U << 10)) //第二版接收
#define RC_KEY_2        ((uint16_t)(1U << 11))
#define RC_KEY_3        ((uint16_t)(1U << 12))
#define RC_KEY_4        ((uint16_t)(1U << 13))
#define RC_KEY_5        ((uint16_t)(1U << 14))


/* ==================== 给外面用的三个函数 ==================== */

/**
 * @brief 初始化。必须在 osKernelStart() 之前调。
 */
void RC_Init(UART_HandleTypeDef *huart);

/**
 * @brief 取一帧。
 * @retval 1 = 取到一帧，0 = 暂时没有
 * @note  在任务里写 while (RC_Poll(&f) != 0U) { ... } 把积压的帧取干净。
 */
uint8_t RC_Poll(RC_Frame_t *out);

/**
 * @brief 往里塞一个字节。串口回调里已经帮你调了，一般不用管。
 */
void RC_PushByte(uint8_t b);

#endif /* RC_RX_H */


