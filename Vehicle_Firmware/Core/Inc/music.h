#ifndef MUSIC_H
#define MUSIC_H
#include <stdint.h>

extern volatile uint8_t g_music_on;
extern volatile uint8_t g_music_track;

void    Music_Init(void);
uint8_t Music_Delay(uint16_t ms);
void    StartMusicTask(void *argument);

#endif
