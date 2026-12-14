/**
* @file    rc_rx.c
 * @brief   遥控器接收库
 *
 * 串口中断收到 1 个字节 -> RC_PushByte 攒成一行 -> 遇到 \n 放进 s_buf
 * 任务里 RC_Poll 取走一行 -> 解析成 RC_Frame_t -> 你自己 osMessageQueuePut
 */

#include <string.h>
#include "rc_rx.h"
#include "vision_rx.h"
/* ==================== 内部变量（外面看不见） ==================== */
//ststic只有在这里用
static UART_HandleTypeDef *s_uart;          /* 从哪个串口收 */
static uint8_t  s_rx_byte;                  /* HAL 每次收一个字节放这里 */

static char     s_line[RC_LINE_MAX];        /* 正在拼的那一行 */
static uint8_t  s_line_len;                 /* 已经拼了几个字符 */

/* 拼好的行放这里排队等任务取。3 个格子：2 个能用，第 3 个空着用来区分"满"和"空" */
#define RC_SLOT   3U
static char     s_buf[RC_SLOT][RC_LINE_MAX];
static volatile uint8_t s_w;                /* 中断写到第几格 */
static volatile uint8_t s_r;                /* 任务读到第几格 */

static uint16_t s_keys_prev;                /* 上一帧按着哪些键，用来算 pressed */
static uint32_t s_last_ms;                  /* 上次收到有效帧的时间 */
static uint8_t  s_online;                   /* 当前是否在线 */

/* 4 路摇杆的中位值。松手时读数不是 2048，就把这里改成你实测的数 *///调！！！！！！！！！！！！！！！！！！！
static uint16_t s_center[4] = { 2048U, 2048U, 2048U, 2048U };



/* ==================== 状态机 ==================== */

/* 一个字符对应哪一位。不认识的字符返回 0（不算错，忽略掉） */
static uint16_t rc_key_bit(char c)
{
 switch (c) {
  case 'A': return RC_KEY_A;
  case 'D': return RC_KEY_D;
  case 'S': return RC_KEY_S;
  case 'W': return RC_KEY_W;
  case 'u': return RC_KEY_UP;
  case 'd': return RC_KEY_DOWN;
  case 'l': return RC_KEY_LEFT;
  case 'r': return RC_KEY_RIGHT;
  case 'R': return RC_KEY_R;
  case 'L': return RC_KEY_L;
  case '1': return RC_KEY_1;
  case '2': return RC_KEY_2;
  case '3': return RC_KEY_3;
  case '4': return RC_KEY_4;
  case '5': return RC_KEY_5;
  default:  return 0U;
 }
}


/* 从 *pp 开始读一个数字，读成功把 *pp 往后移，返回 1；否则返回 0 */
static uint8_t rc_read_num(const char **pp, uint16_t *out)
{
 const char *p = *pp;
 uint32_t    v = 0U;
 uint8_t     n = 0U;

 while ((*p >= '0') && (*p <= '9')) {
  v = v * 10U + (uint32_t)(*p - '0');
  p++;
  n++;
  if (n > 4U) {                   /* 4095 只有 4 位，再多就是坏数据 */
   return 0U;
  }
 }
 if (n == 0U) {                      /* 一个数字都没有 */
  return 0U;
 }
 if (v > 4095U) {                    /* ADC 最大 4095 */
  return 0U;
 }

 *out = (uint16_t)v;
 *pp  = p;
 return 1U;
}



/* 原始值 -> -1000~+1000，中间带死区。第 i 路用第 i 个中位 */
static int16_t rc_norm(uint8_t i, uint16_t raw)
{
 int32_t center = (int32_t)s_center[i];
 int32_t dz     = (int32_t)RC_DEADZONE;
 int32_t v      = (int32_t)raw - center;
 int32_t den;

 if (v > dz) {
  den = 4095 - center - dz;       /* 往正方向还剩多少格 */
  if (den < 1) { den = 1; }       /* 分母不能是 0，否则跑飞 */
  v = (v - dz) * 1000 / den;
 } else if (v < -dz) {
  den = center - dz;              /* 往负方向还剩多少格 */
  if (den < 1) { den = 1; }
  v = (v + dz) * 1000 / den;
 } else {
  v = 0;                          /* 在死区里，一律当没动 */
 }

 if (v > 1000)  { v = 1000; }
 if (v < -1000) { v = -1000; }
 return (int16_t)v;
}


/* 把一行文字解析成结构体。成功返回 1，坏帧返回 0 */
static uint8_t rc_parse(const char *s, RC_Frame_t *out)
{
 uint16_t    keys = 0U;
 uint16_t    ch[4];
 const char *p = s;
 uint8_t     i;

 /* 第 1 步：前面的字母串，遇到第一个逗号停 */
 while ((*p != ',') && (*p != '\0')) {
  keys |= rc_key_bit(*p);
  p++;
 }
 if (*p != ',') {
  return 0U;
 }
 p++;

 /* 第 2 步：四个数字，中间用逗号隔开 */
 for (i = 0U; i < 4U; i++) {
  if (rc_read_num(&p, &ch[i]) == 0U) {
   return 0U;
  }
  if (i < 3U) {
   if (*p != ',') {
    return 0U;
   }
   p++;
  }
 }
 if (*p != '\0') {
  return 0U;
 }

 /* 第 3 步：填结构体 */
 out->keys    = keys;
 out->pressed = (uint16_t)(keys & (uint16_t)(~s_keys_prev));
 s_keys_prev  = keys;

 for (i = 0U; i < 4U; i++) {
  out->ch[i]   = ch[i];
  out->axis[i] = rc_norm(i, ch[i]);
 }
 out->online = 1U;
 return 1U;
}


void RC_Init(UART_HandleTypeDef *huart)
{
 if (huart == NULL) {
  return;
 }

 s_uart      = huart;
 s_line_len  = 0U;
 s_w         = 0U;
 s_r         = 0U;
 s_keys_prev = 0U;
 s_online    = 0U;
 s_last_ms   = HAL_GetTick();

 memset(s_line, 0, sizeof(s_line));
 memset(s_buf,  0, sizeof(s_buf));

 HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1U);    /* 开第一个字节的接收 */
}

void RC_PushByte(uint8_t b)
{
 uint8_t next;

 if (b == (uint8_t)'\r') {                        /* \r 直接扔掉 */
  return;
 }

 if (b == (uint8_t)'\n') {                        /* 一行结束了 */
  if (s_line_len == 0U) {
   return;                                  /* 空行，不管 */
  }
  s_line[s_line_len] = '\0';

  /* 算下一格。如果下一格是任务还没读的那格，说明满了，扔掉最旧的一行 */
  next = (uint8_t)((s_w + 1U) % RC_SLOT);
  if (next == s_r) {
   s_r = (uint8_t)((s_r + 1U) % RC_SLOT);
  }

  memcpy(s_buf[s_w], s_line, (size_t)s_line_len + 1U);
  s_w        = next;
  s_line_len = 0U;
  return;
 }

 if (s_line_len < (RC_LINE_MAX - 1U)) {
  s_line[s_line_len] = (char)b;
  s_line_len++;
 } else {
  s_line_len = 0U;                             /* 太长，整行扔掉重来 */
 }
}


uint8_t RC_Poll(RC_Frame_t *out)
{
 char     line[RC_LINE_MAX];
 uint32_t primask;
 uint8_t  i;

 if (out == NULL) {
  return 0U;
 }

 /* 1. 掉线了就先报一帧，只报一次 */
 if ((s_online != 0U) && ((HAL_GetTick() - s_last_ms) > RC_TIMEOUT_MS)) {
  s_online    = 0U;
  s_keys_prev = 0U;

  out->keys    = 0U;
  out->pressed = 0U;
  out->online  = 0U;
  for (i = 0U; i < 4U; i++) {
   out->ch[i]   = s_center[i];
   out->axis[i] = 0;
  }
  return 1U;
 }

 /* 2. 取一行。关中断，免得跟串口中断抢 s_buf */
 primask = __get_PRIMASK();
 __disable_irq();
 if (s_r == s_w) {                       /* 读写指针一样 = 里面是空的 */
  if (primask == 0U) {
   __enable_irq();
  }
  return 0U;
 }
 memcpy(line, s_buf[s_r], sizeof(line));
 s_r = (uint8_t)((s_r + 1U) % RC_SLOT);
 if (primask == 0U) {
  __enable_irq();
 }

 /* 3. 解析。坏帧就当没收到 */
 if (rc_parse(line, out) == 0U) {
  return 0U;
 }

 s_online  = 1U;
 s_last_ms = HAL_GetTick();
 return 1U;
}




/* ==================== HAL 回调 ==================== */

/* 收到一个字节时 HAL 自动调这里 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
 if ((s_uart != NULL) && (huart->Instance == s_uart->Instance)) {
  RC_PushByte(s_rx_byte);
  HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1U);
 } else if (huart->Instance == UART5) {
  Vision_PushByte(v_rx_byte);
  HAL_UART_Receive_IT(&huart5, &v_rx_byte, 1U);
 }
}

/* 串口出错（最常见是溢出 ORE）时 HAL 调这里。不清标志就再也不收了 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
 if ((s_uart != NULL) && (huart->Instance == s_uart->Instance)) {
  __HAL_UART_CLEAR_OREFLAG(huart);
  HAL_UART_Receive_IT(s_uart, &s_rx_byte, 1U);
 } else if (huart->Instance == UART5) {         //视觉到来
  __HAL_UART_CLEAR_OREFLAG(huart);            /* 不清溢出标志，之后就永远收不到了 */
  HAL_UART_Receive_IT(&huart5, &v_rx_byte, 1U);   /* 这里不要 PushByte：出错时没有有效字节 */
 }
}








//硬件陈耀文删掉了我的20天前的注释“HELLO，现在是凌晨俩点”我懒得找原位置了