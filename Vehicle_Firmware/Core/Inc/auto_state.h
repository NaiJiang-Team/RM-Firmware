#ifndef AUTO_STATE_H
#define AUTO_STATE_H

#include <stdint.h>

typedef enum {
    AUTO_WAIT_START = 0,
    AUTO_WAIT_VISION,    /* 发车后原地等视觉号码：等到就走，我目前想的是5秒没等到也走，胆识这样就是固定走二号路线了 */
    AUTO_START,          /* 起步直行，直到压上起跑线又走过去 */
    AUTO_SELECT,         /* 按视觉给的 1/2/3 强行偏一下车头 */
    AUTO_TRACE1,
    AUTO_CORNER_ALIGN,   /* 判定到直角：先直行，直到探头全白（车身中心到拐点） */
    AUTO_CORNER_TURN,    /* 原地转，转到中间三路压到线，转完直接回 AUTO_TRACE1 */
    AUTO_LOOP,           /* 圆环：往里拐 → 绕环 → 往外切 */
    AUTO_STOP,
    AUTO_FAIL
} AutoState_t; //枚举一下所有我想到的状态

void        Auto_Start(void);      //进入状态机
void        Auto_Abort(void);     //刚开始的停车
void        Auto_Task(void);       //开始任务
AutoState_t Auto_GetState(void);    //告诉目前在哪一个       Auto这个是返回类型

#endif