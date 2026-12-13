#ifndef __IRREMOTE_H
#define __IRREMOTE_H

#include "stm32f10x.h"

/* =========================================================================
 * Non-Blocking NEC Infrared Remote Driver (Onboard IR Receiver on PA8)
 *
 * Hardware:
 *   - Receiver OUT : PA8 (EXTI_Line8, falling-edge interrupt, internal pull-up)
 *   - Microsecond timer: TIM3 free-running at 1 MHz (1 us/tick, reset per edge)
 *   - ISR runtime  : < 1.5 us per falling edge (ZERO Delay_us / ZERO PID jitter!)
 *
 * Key Codes verified against official "ZYSTM32遥控器按键表.jpg" (Car-MP3 NEC):
 *   32-bit MSB-first code = 0x00FF[CMD][~CMD], where CMD = (raw >> 8) & 0xFF.
 * ========================================================================= */
#define IR_KEY_NONE         0x00U

/* Row 1: CH- / CH / CH+ */
#define IR_KEY_CH_MINUS     0xA2U   /* 0xFFA25D : Previous Task */
#define IR_KEY_CH           0x62U   /* 0xFF629D : Standby Magnet Toggle Test */
#define IR_KEY_CH_PLUS      0xE2U   /* 0xFFE21D : Next Task */

/* Row 2: PREV / NEXT / PLAY-PAUSE */
#define IR_KEY_PREV         0x22U   /* 0xFF22DD : Previous Mock Card 1 */
#define IR_KEY_NEXT         0x02U   /* 0xFF02FD : EMERGENCY STOP / Standby */
#define IR_KEY_PLAY         0xC2U   /* 0xFFC23D : START Mission / E-STOP */

/* Row 3: VOL- / VOL+ / EQ */
#define IR_KEY_VOL_MINUS    0xE0U   /* 0xFFE01F : Reserved / Speed/Lock toggle */
#define IR_KEY_VOL_PLUS     0xA8U   /* 0xFFA857 : Reserved / Print status */
#define IR_KEY_EQ           0x90U   /* 0xFF906F : Mute / Unmute Buzzer */

/* Row 4: 0 / 100+ / 200+ */
#define IR_KEY_0            0x68U   /* 0xFF6897 : EMERGENCY STOP / Reset */
#define IR_KEY_100_PLUS     0x98U   /* 0xFF9867 : Motor Right Trim +1 (fix right drift) / Mock C2+ */
#define IR_KEY_200_PLUS     0xB0U   /* 0xFFB04F : Motor Right Trim -1 (fix left drift)  / Mock C2- */

/* Row 5: 1 / 2 / 3 */
#define IR_KEY_1            0x30U   /* 0xFF30CF : Select Task 1 (E-Park) */
#define IR_KEY_2            0x18U   /* 0xFF18E7 : Select Task 2 (Recognize) */
#define IR_KEY_3            0x7AU   /* 0xFF7A85 : Select Task 3 (Go ABCD) */

/* Row 6: 4 / 5 / 6 */
#define IR_KEY_4            0x10U   /* 0xFF10EF : Select Task 4 (Adv1 Deliver) */
#define IR_KEY_5            0x38U   /* 0xFF38C7 : Select Task 5 (Adv2 Transfer) */
#define IR_KEY_6            0x5AU   /* 0xFF5AA5 : Mock Card1=A / Live Inject A */

/* Row 7: 7 / 8 / 9 */
#define IR_KEY_7            0x42U   /* 0xFF42BD : Mock Card1=B / Live Inject B */
#define IR_KEY_8            0x4AU   /* 0xFF4AB5 : Mock Card1=C / Live Inject C */
#define IR_KEY_9            0x52U   /* 0xFF52AD : Mock Card1=D / Live Inject D */

/* Minimum cooldown between consecutive accepted keypresses (10ms ticks) */
#define IR_KEY_COOLDOWN_TICKS   22U /* 220ms anti-double-trigger guard */

void        IrRemote_Init(void);

/* Enable or disable EXTI8 reception (e.g. lock out stray IR light during official run) */
void        IrRemote_SetEnable(uint8_t enable);
uint8_t     IrRemote_IsEnabled(void);

/* Call every 10ms in main loop to update cooldown timer */
void        IrRemote_Tick10ms(void);

/* Non-blocking pop: returns 1 and writes command byte into *cmd_out if a new key arrived */
uint8_t     IrRemote_PopKey(uint8_t *cmd_out);

/* Returns last raw 32-bit NEC frame (for UART1 diagnostics) */
uint32_t    IrRemote_GetLastRawCode(void);

/* Human-readable key label (e.g. "1", "PLAY", "CH+") */
const char *IrRemote_KeyName(uint8_t cmd);

#endif
