#ifndef __TIMER_H
#define __TIMER_H

#include "stm32f10x.h"

extern volatile uint8_t  g_track_tick_flag;
extern volatile uint32_t g_sys_tick_10ms;

/* Initialize TIM2 for periodic 10ms interrupt (100Hz) */
void Timer2_Init(void);

#endif
