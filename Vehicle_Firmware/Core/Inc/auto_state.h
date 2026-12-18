#ifndef AUTO_STATE_H
#define AUTO_STATE_H

#include <stdint.h>

typedef enum {
    AUTO_WAIT_START = 0,
    AUTO_WAIT_VISION,    //发车后原地等视觉号码：等到就走，5 秒没等到也走
    AUTO_START,          //起步直行，直到压上起跑线又走过去
    AUTO_SELECT,             //五路全压：按路线号转一下车头，转到分支线
    AUTO_TRACE1,         //循迹
    AUTO_CORNER_TURN, //原地转，转到中间三路压线
    AUTO_FINISH,           //借鉴李广昕的思路，调用舵机放下积木（感谢思路提供）
    AUTO_BACK,             //放完积木后剩余时间够就普通循迹跑回去
    AUTO_LOOP,
    AUTO_STOP,
    AUTO_FAIL
} AutoState_t;

void        Auto_Start(void);      //进入状态机
void        Auto_Abort(void);     //刚开始的停车
void        Auto_Task(void);       //开始任务
AutoState_t Auto_GetState(void);    //告诉目前在哪一个       Auto这个是返回类型

#endif