#include "music.h"
#include "beep.h"
#include "chassis_ctrl.h"
#include "main.h"
#include "cmsis_os.h"

volatile uint8_t g_music_on    = 0U;
volatile uint8_t g_music_track = 1U;

static volatile uint8_t s_playing_track = 0xFFU;

void Music_Init(void)
{
    g_music_on = 0U;
    BEEP_Init();
}

uint8_t Music_Delay(uint16_t ms)
{
    uint32_t t0 = HAL_GetTick();

    while ((HAL_GetTick() - t0) < (uint32_t)ms) {
        if ((g_music_on == 0U) || (Chassis_IsAuto() != 0U) || (g_music_track != s_playing_track)) {
            BEEP_Stop();
            return 0U;
        }
        osDelay(5U);
    }
    return 1U;
}

void StartMusicTask(void *music)
{
    (void)music;

    for (;;) {
        if ((g_music_on == 0U) || (Chassis_IsAuto() != 0U)) {
            BEEP_Stop();
            g_music_on = 0U;
            s_playing_track = 0xFFU;
            osDelay(20U);
            continue;
        }

        s_playing_track = g_music_track;

        if (g_music_track == 0U) {
            Play_SirenDemo();  //
        } else {
            Play_MoChouXiang();//精心采用网络开源
        }
        osDelay(500U);
    }
}
