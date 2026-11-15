#include "bus_servo.h"

/* ============================================================
 * 内部变量
 * ============================================================ */

/* 记住是哪个串口，BS_Init 里给 */
static UART_HandleTypeDef *s_uart = 0;

/* 拼命令用的草稿纸，只有这一个，因为发送是"发完再干别的" */
static char s_buf[BS_BUF_SIZE];

/* ============================================================
 * 拼字符串的小工具
 * ============================================================ */

/* 把 v 写成 3 位十进制，例如 7 -> "007"，接在 p 后面，返回新的写位置 */
static char *bs_put3(char *p, uint8_t v)
{
    p[0] = (char)('0' + ((v / 100U) % 10U));
    p[1] = (char)('0' + ((v / 10U) % 10U));
    p[2] = (char)('0' + (v % 10U));
    return p + 3;
}

/* 把 v 写成 4 位十进制，例如 800 -> "0800" */
static char *bs_put4(char *p, uint16_t v)
{
    p[0] = (char)('0' + ((v / 1000U) % 10U));
    p[1] = (char)('0' + ((v / 100U) % 10U));
    p[2] = (char)('0' + ((v / 10U) % 10U));
    p[3] = (char)('0' + (v % 10U));
    return p + 4;
}

/* 真正往串口写的唯一出口 */
static void bs_send(const char *s, uint16_t len)
{
    if (s_uart == 0)
    {
        return;
    }
    (void)HAL_UART_Transmit(s_uart, (uint8_t *)s, len, 50U);
}

/* 把脉宽夹在 500~2500 之间，防止手抖填进 3000 */
static uint16_t bs_clamp_pwm(uint16_t pwm)
{
    if (pwm < BS_PWM_MIN)
    {
        return BS_PWM_MIN;
    }
    if (pwm > BS_PWM_MAX)
    {
        return BS_PWM_MAX;
    }
    return pwm;
}

/* 把时间夹在 0~9999 之间 */
static uint16_t bs_clamp_time(uint16_t t)
{
    if (t > BS_T_MAX)
    {
        return BS_T_MAX;
    }
    return t;
}

/* ============================================================
 * 拼一条"一个舵机"的命令：#000P1500T1000!
 * 返回这条命令有多少字节
 * ============================================================ */
static uint16_t bs_build_one(char *p, uint8_t id, uint16_t pwm, uint16_t time_ms)
{
    char *q = p;

    *q = '#';
    q++;

    q = bs_put3(q, id);

    *q = 'P';
    q++;
    q = bs_put4(q, bs_clamp_pwm(pwm));

    *q = 'T';
    q++;
    q = bs_put4(q, bs_clamp_time(time_ms));

    *q = '!';
    q++;

    return (uint16_t)(q - p);
}

/* ============================================================
 * 对外函数
 * ============================================================ */

void BS_Init(UART_HandleTypeDef *huart)
{
    s_uart = huart;
}

void BS_Move(uint8_t id, uint16_t pwm, uint16_t time_ms)
{
    uint16_t len = bs_build_one(s_buf, id, pwm, time_ms);
    bs_send(s_buf, len);
}

void BS_MoveDeg(uint8_t id, int16_t deg, uint16_t time_ms)
{
    BS_Move(id, BS_DegToPwm(deg), time_ms);
}

void BS_Freeze(uint8_t id)
{
    char *q = s_buf;

    *q = '#';
    q++;
    q = bs_put3(q, id);

    *q = 'P'; q++;
    *q = 'U'; q++;
    *q = 'L'; q++;
    *q = 'K'; q++;
    *q = '!'; q++;

    bs_send(s_buf, (uint16_t)(q - s_buf));
}

void BS_Hold(uint8_t id)
{
    char *q = s_buf;

    *q = '#';
    q++;
    q = bs_put3(q, id);

    *q = 'P'; q++;
    *q = 'U'; q++;
    *q = 'L'; q++;
    *q = 'R'; q++;
    *q = '!'; q++;

    bs_send(s_buf, (uint16_t)(q - s_buf));
}

void BS_Stop(uint8_t id)
{
    char *q = s_buf;

    *q = '#';
    q++;
    q = bs_put3(q, id);

    *q = 'P'; q++;
    *q = 'D'; q++;
    *q = 'S'; q++;
    *q = 'T'; q++;
    *q = '!'; q++;

    bs_send(s_buf, (uint16_t)(q - s_buf));
}

void BS_SetMode(uint8_t id, uint8_t mode)
{
    char *q = s_buf;

    if (mode < 1U)
    {
        mode = 1U;
    }
    if (mode > 8U)
    {
        mode = 8U;
    }

    *q = '#';
    q++;
    q = bs_put3(q, id);

    *q = 'P'; q++;
    *q = 'M'; q++;
    *q = 'O'; q++;
    *q = 'D'; q++;

    *q = (char)('0' + mode);
    q++;

    *q = '!'; q++;

    bs_send(s_buf, (uint16_t)(q - s_buf));
}

void BS_SetID(uint8_t old_id, uint8_t new_id)
{
    char *q = s_buf;

    *q = '#';
    q++;
    q = bs_put3(q, old_id);

    *q = 'P'; q++;
    *q = 'I'; q++;
    *q = 'D'; q++;

    q = bs_put3(q, new_id);

    *q = '!'; q++;

    bs_send(s_buf, (uint16_t)(q - s_buf));
}

uint8_t BS_MoveGroup(const BS_Cmd_t *list, uint8_t n)
{
    char *q = s_buf;
    uint8_t i;

    if (list == 0 || n == 0U)
    {
        return 0;
    }
    if (n > BS_GROUP_MAX)
    {
        return 0;
    }

    *q = '{';
    q++;

    for (i = 0; i < n; i++)
    {
        q += bs_build_one(q, list[i].id, list[i].pwm, list[i].time_ms);
    }

    *q = '}';
    q++;

    bs_send(s_buf, (uint16_t)(q - s_buf));
    return 1;
}

uint8_t BS_ReadPos(uint8_t id, uint16_t *pwm)
{
    uint8_t rx[24];
    uint8_t n = 0;
    uint8_t got = 0;
    uint8_t b = 0;
    uint32_t i;
    char *q;

    if (s_uart == 0 || pwm == 0)
    {
        return 0;
    }

    /* 1. 先把线上残留的字节读干净，不然会把上一条命令的回声当成回答 */
    while (HAL_UART_Receive(s_uart, &b, 1U, 2U) == HAL_OK)
    {
    }

    /* 2. 发 #000PRAD! */
    q = s_buf;
    *q = '#'; q++;
    q = bs_put3(q, id);
    *q = 'P'; q++;
    *q = 'R'; q++;
    *q = 'A'; q++;
    *q = 'D'; q++;
    *q = '!'; q++;
    bs_send(s_buf, (uint16_t)(q - s_buf));

    /* 3. 收到 ! 为止，最多收 23 个字节 */
    while (n < (uint8_t)(sizeof(rx) - 1U))
    {
        if (HAL_UART_Receive(s_uart, &rx[n], 1U, 60U) != HAL_OK)
        {
            break;
        }
        n++;
        if (rx[n - 1U] == '!')
        {
            got = 1U;
            break;
        }
    }

    if (got == 0U)
    {
        return 0;
    }

    /* 4. 在收到的字节里找 "P 后面紧跟 4 个数字"
          命令回声 #000PRAD! 里 P 后面是 R，自动被跳过 */
    for (i = 0; i + 4U < (uint32_t)n; i++)
    {
        if (rx[i] != 'P')
        {
            continue;
        }
        if (rx[i + 1U] < '0' || rx[i + 1U] > '9')
        {
            continue;
        }
        if (rx[i + 2U] < '0' || rx[i + 2U] > '9')
        {
            continue;
        }
        if (rx[i + 3U] < '0' || rx[i + 3U] > '9')
        {
            continue;
        }
        if (rx[i + 4U] < '0' || rx[i + 4U] > '9')
        {
            continue;
        }

        *pwm = (uint16_t)(((uint16_t)(rx[i + 1U] - '0') * 1000U)
                        + ((uint16_t)(rx[i + 2U] - '0') * 100U)
                        + ((uint16_t)(rx[i + 3U] - '0') * 10U)
                        +  (uint16_t)(rx[i + 4U] - '0'));
        return 1U;
    }

    return 0;
}

uint16_t BS_DegToPwm(int16_t deg)
{
    uint32_t d;

    if (deg < 0)
    {
        deg = 0;
    }
    if (deg > 270)
    {
        deg = 270;
    }

    d = (uint32_t)deg;
    return (uint16_t)(BS_PWM_MIN + (d * (BS_PWM_MAX - BS_PWM_MIN)) / 270U);
}

int16_t BS_PwmToDeg(uint16_t pwm)
{
    uint32_t p;

    if (pwm <= BS_PWM_MIN)
    {
        return 0;
    }
    if (pwm >= BS_PWM_MAX)
    {
        return 270;
    }

    p = (uint32_t)(pwm - BS_PWM_MIN);
    return (int16_t)((p * 270U) / (BS_PWM_MAX - BS_PWM_MIN));
}
