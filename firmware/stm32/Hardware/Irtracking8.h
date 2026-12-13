#ifndef __IRTRACKING8_H
#define __IRTRACKING8_H

#include "stm32f10x.h"

/* =========================================================================
 * 8-Channel IR Line Tracking Sensor Pin Mapping (STM32F103C8T6 Blue Pill)
 * Straight (untwisted) ribbon cable to green board header (PA7..PA0 L->R):
 *   5V  -> 5V
 *   GND -> GND
 *   Car Leftmost  -> PA7
 *   ...
 *   Car Rightmost -> PA0
 * ========================================================================= */

#define IR8_GPIO_CLK            RCC_APB2Periph_GPIOA
#define IR8_GPIO_PORT           GPIOA
#define IR8_GPIO_PINS           (GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3 | \
                                 GPIO_Pin_4 | GPIO_Pin_5 | GPIO_Pin_6 | GPIO_Pin_7)

/* Active logic level when probe detects the black line:
 * Yahboom 8-channel IR sensor outputs 0 (LOW, LED ON) on black line, 1 on white.
 * Change to 1 if tracking a white line on black background or using inverted logic.
 */
#define IR8_LINE_ACTIVE_LEVEL   0

/* Sensor physical mounting direction:
 * 0: PA0 is Car LEFTMOST, PA7 is Car RIGHTMOST.
 * 1: PA7 is Car LEFTMOST, PA0 is Car RIGHTMOST (straight untwisted ribbon cable).
 */
#define IR8_REVERSE_ORDER       1

void Irtracking8_Init(void);

/* Returns raw 8-bit GPIOA[7:0] register state (bit0 = PA0/X1 .. bit7 = PA7/X8) */
uint8_t Irtracking8_ReadRawMask(void);

/* Returns normalized line mask where bit7 = Leftmost(X1) .. bit0 = Rightmost(X8),
 * and bit = 1 means BLACK LINE DETECTED, bit = 0 means WHITE SURFACE.
 */
uint8_t Irtracking8_ReadLineMask(void);

/* Fills state[0..7] from Left(X1) to Right(X8): 1 = on black line, 0 = white */
void Irtracking8_ReadArray(uint8_t state[8]);

#endif
