#ifndef AUTO_STATE_H
#define AUTO_STATE_H

#include <stdint.h>

typedef enum {
    AUTO_WAIT_START = 0,
    AUTO_GET_ROUTE,
    AUTO_GOTO_LINE,
    AUTO_TRACE1,
    AUTO_LOOP,
    AUTO_TO_TUNNEL,
    AUTO_WAIT_GREEN,
    AUTO_PASS_TUNNEL,
    AUTO_TRACE2,
    AUTO_STOP,
    AUTO_FAIL
} AutoState_t; //枚举一下所有我想到的状态

void        Auto_Start(void);      //进入状态机
void        Auto_Abort(void);     //刚开始的停车
void        Auto_Task(void);       //开始任务
AutoState_t Auto_GetState(void);    //告诉目前在哪一个       Auto这个是返回类型

#endif