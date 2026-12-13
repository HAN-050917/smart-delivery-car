#ifndef __LED_H
#define __LED_H

#include "stm32f10x.h"

/* STM32F103C8T6 Blue Pill onboard LED: PC13 (active LOW)
 * Note: Do NOT use PA1/PA2 here because PA0~PA7 are used by X1~X8 IR sensors.
 */
void LED_Init(void);
void LED_ON(void);
void LED_OFF(void);
void LED_Toggle(void);

#endif
