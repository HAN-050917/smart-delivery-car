#ifndef __ELECTROMAGNET_H
#define __ELECTROMAGNET_H

#include "stm32f10x.h"

/* =========================================================================
 * Electromagnet Driver (MOS / Trigger Module Control on PA12)
 *
 * Wiring:
 *   TRIG / PWM -> PA12 (J6 Infrared Obstacle Port 2 signal pin, or H2 pin 9)
 *   GND        -> Common GND with STM32 and 5V DC-DC (MP1584)
 *   Power      -> 5V DC-DC (MP1584) -> MOS module VIN / Magnet load
 *
 * Active polarity switch:
 *   1: HIGH-level active (PA12 = 1 -> ON / attract, PA12 = 0 -> OFF / release)
 *      Matches standard TRIG/PWM MOS switch modules (D4184 / LR7843 / AOD4184).
 *   0: LOW-level active  (PA12 = 0 -> ON / attract, PA12 = 1 -> OFF / release)
 *      Use if your relay/driver module is low-level triggered.
 * ========================================================================= */
#define ELECTROMAGNET_GPIO_CLK      RCC_APB2Periph_GPIOA
#define ELECTROMAGNET_GPIO_PORT     GPIOA
#define ELECTROMAGNET_GPIO_PIN      GPIO_Pin_12

#define ELECTROMAGNET_ACTIVE_HIGH   1

/* Initialize PA12 as push-pull output, defaulting to OFF without glitch */
void Electromagnet_Init(void);

/* Energize electromagnet (attract) */
void Electromagnet_ON(void);

/* De-energize electromagnet (release) */
void Electromagnet_OFF(void);

/* Toggle electromagnet state */
void Electromagnet_Toggle(void);

/* Set state explicitly: non-zero = ON, 0 = OFF */
void Electromagnet_Set(uint8_t on);

/* Query logical state: returns 1 if ON, 0 if OFF */
uint8_t Electromagnet_IsOn(void);

/* Query actual PA12 output level: returns 1 if HIGH, 0 if LOW */
uint8_t Electromagnet_ReadPinLevel(void);

#endif
