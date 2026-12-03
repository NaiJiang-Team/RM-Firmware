//
// Created by QQZZ on 2026/11/17.
//


#include "cmsis_os.h"
#include "rc_rx.h"

extern osMessageQueueId_t RC_Queue;
extern osMessageQueueId_t Arm_RC_QueueHandle;

void StartLoRaRxParseTask(void *argument)
{
    /* USER CODE BEGIN StartLoRaRxParseTask */
    RC_Frame_t f;

    for(;;)
    {
        /* 把攒着的帧全部取出来，每帧发给队列 */
        while (RC_Poll(&f) != 0U)
        {
            osMessageQueuePut(RC_Queue, &f, 0U, 0U);
            osMessageQueuePut(Arm_RC_QueueHandle, &f, 0U, 0U);
        }
        osDelay(2);
    }
    /* USER CODE END StartLoRaRxParseTask */
}