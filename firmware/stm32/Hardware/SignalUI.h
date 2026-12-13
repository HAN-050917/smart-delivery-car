#ifndef __SIGNALUI_H
#define __SIGNALUI_H

#include "stm32f10x.h"
#include "Camera.h"

/* =========================================================================
 * Unified Audio-Visual-Display Signal Engine (Buzzer PB0 + LED PC13 + OLED)
 *
 * Non-blocking 10ms-tick sequencer: NEVER blocks PID with Delay_ms()!
 * Unified Encoding Table (easy for judges & operators to distinguish):
 *   - STANDBY      : Silent             | LED slow 0.5Hz breath   | Live sensors + task
 *   - TASK_SELECT  : T short pips(1..5) | LED sync T flashes      | Highlight task T1..T5
 *   - START        : 1 medium (180ms)   | LED solid ON            | [RUN] banner
 *   - RECOGNIZING  : Silent             | LED fast 5Hz scan blink | SCAN CARD 1/2...
 *   - LETTER A/B/C/D: 1/2/3/4 beeps     | LED sync 1/2/3/4 pulses | >>> TARGET: [X] <<<
 *   - MAG_PICK     : Short-Long (.-)    | LED solid ON            | MAG: ON [HOLD]
 *   - MAG_DROP     : Long-Short (-.)    | LED brief blink         | MAG: OFF [DROP]
 *   - ARRIVE_DONE  : Long-Short-Short   | LED double-heartbeat    | *** DONE! [X] ***
 *   - ERROR/ESTOP  : 5 rapid alarms     | LED 10Hz rapid strobe   | !! FAULT / STOP !!
 * ========================================================================= */
#define SIGNAL_BUZZER_ENABLE_DEFAULT    1U  /* 1: Sound ON, 0: Silent mode (OLED + LED only) */

typedef enum
{
	SIG_EVT_STANDBY = 0,
	SIG_EVT_TASK_SELECT,    /* param = task index 1..5 */
	SIG_EVT_START,
	SIG_EVT_RECOGNIZING,
	SIG_EVT_LETTER_A,       /* 1 beep + 1 LED pulse */
	SIG_EVT_LETTER_B,       /* 2 beeps + 2 LED pulses */
	SIG_EVT_LETTER_C,       /* 3 beeps + 3 LED pulses */
	SIG_EVT_LETTER_D,       /* 4 beeps + 4 LED pulses */
	SIG_EVT_MAG_PICK,       /* Short-Long (.-) */
	SIG_EVT_MAG_DROP,       /* Long-Short (-.) */
	SIG_EVT_ARRIVE_DONE,    /* Victory Long-Short-Short (-..) */
	SIG_EVT_ERROR           /* 5 rapid alarms */
} SignalEvent_t;

void    SignalUI_Init(void);
void    SignalUI_SetBuzzerEnable(uint8_t enable);
uint8_t SignalUI_GetBuzzerEnable(void);

/* Trigger a unified buzzer + LED event (non-blocking).
 * param is used for SIG_EVT_TASK_SELECT (1..5), ignored otherwise.
 */
void    SignalUI_Trigger(SignalEvent_t evt, uint8_t param);
void    SignalUI_TriggerLetter(CamLetter_t letter);

/* Must be called every 10ms in main loop */
void    SignalUI_Tick10ms(void);

/* Returns 1 while a buzzer/LED burst pattern (e.g. A/B/C/D beeps) is still playing */
uint8_t SignalUI_IsPatternBusy(void);

/* OLED screen helpers (call ONLY when stationary or on major state transitions!) */
void SignalUI_OLED_DrawStandby(uint8_t task_id, const char *task_tag,
                               CamLetter_t mock_c1, CamLetter_t mock_c2,
                               uint8_t f8_mask, uint8_t r4_mask,
                               uint16_t extra_ticks,
                               uint16_t auto_rem_ticks, uint8_t buzzer_en);

void SignalUI_OLED_DrawPhase(uint8_t task_id, const char *phase_str,
                             CamLetter_t c1, CamLetter_t c2,
                             uint8_t mag_on, uint32_t elapsed_ticks);

void SignalUI_OLED_DrawLetterBanner(uint8_t stage_id, CamLetter_t letter,
                                    uint32_t elapsed_ticks);

void SignalUI_OLED_DrawDone(uint8_t task_id, char zone_char,
                            CamLetter_t c1, CamLetter_t c2,
                            uint32_t elapsed_ticks);

void SignalUI_OLED_DrawError(uint8_t task_id, const char *reason_str);

#endif
