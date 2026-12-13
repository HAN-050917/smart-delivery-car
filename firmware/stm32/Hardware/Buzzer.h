#ifndef __BUZZER_H
#define __BUZZER_H

#include "stm32f10x.h"

/* =========================================================================
 * Onboard Active Buzzer (BUZ1 on ZY10B Green Expansion Board)
 * Circuit: 3.3V -> BUZ1 -> SS8050 NPN transistor <- 1.5k <- PB0
 * Logic  : PB0 = HIGH (1) -> Buzzer ON; PB0 = LOW (0) -> Buzzer OFF
 * ========================================================================= */
#define BUZZER_GPIO_CLK     RCC_APB2Periph_GPIOB
#define BUZZER_GPIO_PORT    GPIOB
#define BUZZER_GPIO_PIN     GPIO_Pin_0

void Buzzer_Init(void);
void Buzzer_ON(void);
void Buzzer_OFF(void);
void Buzzer_Beep(uint16_t duration_ms);
void Buzzer_BeepTimes(uint8_t count, uint16_t on_ms, uint16_t off_ms);

#endif
