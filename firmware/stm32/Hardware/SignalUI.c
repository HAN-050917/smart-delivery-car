#include "SignalUI.h"
#include "Buzzer.h"
#include "LED.h"
#include "OLED.h"
#include "robot.h"

#define SIG_MAX_STEPS   8U

typedef struct
{
	uint16_t on_ticks;      /* 10ms units */
	uint16_t off_ticks;     /* 10ms units */
} SigPulse_t;

typedef enum
{
	LED_BG_OFF = 0,
	LED_BG_SOLID_ON,
	LED_BG_SLOW_BREATH,     /* 0.5 Hz standby heartbeat */
	LED_BG_SCAN_FAST,       /* 5 Hz scanning blink */
	LED_BG_DONE_HEARTBEAT,  /* Double flash + pause */
	LED_BG_ERR_STROBE       /* 10 Hz fault strobe */
} LedBgMode_t;

static uint8_t     s_buz_enable = SIGNAL_BUZZER_ENABLE_DEFAULT;
static SigPulse_t  s_steps[SIG_MAX_STEPS];
static uint8_t     s_step_cnt = 0;
static uint8_t     s_step_idx = 0;
static uint8_t     s_in_on = 0;
static uint16_t    s_step_rem = 0;
static uint8_t     s_sync_led = 0;

static LedBgMode_t s_led_bg = LED_BG_SLOW_BREATH;
static uint16_t    s_bg_tick = 0;

static void SignalUI_ClearPattern(void)
{
	s_step_cnt = 0;
	s_step_idx = 0;
	s_in_on = 0;
	s_step_rem = 0;
	s_sync_led = 0;
	Buzzer_OFF();
}

static void SignalUI_StartPattern(uint8_t count, uint8_t sync_led)
{
	if (count == 0U)
	{
		SignalUI_ClearPattern();
		return;
	}
	if (count > SIG_MAX_STEPS)
	{
		count = SIG_MAX_STEPS;
	}
	s_step_cnt = count;
	s_step_idx = 0;
	s_in_on = 1U;
	s_step_rem = s_steps[0].on_ticks;
	s_sync_led = sync_led;

	if (s_buz_enable && (s_step_rem > 0U))
	{
		Buzzer_ON();
	}
	else
	{
		Buzzer_OFF();
	}

	if (s_sync_led)
	{
		if (s_step_rem > 0U) LED_ON();
		else LED_OFF();
	}
}

void SignalUI_Init(void)
{
	Buzzer_Init();
	LED_Init();
	s_buz_enable = SIGNAL_BUZZER_ENABLE_DEFAULT;
	s_led_bg = LED_BG_SLOW_BREATH;
	s_bg_tick = 0;
	SignalUI_ClearPattern();
}

void SignalUI_SetBuzzerEnable(uint8_t enable)
{
	s_buz_enable = (enable != 0U) ? 1U : 0U;
	if (!s_buz_enable)
	{
		Buzzer_OFF();
	}
}

uint8_t SignalUI_GetBuzzerEnable(void)
{
	return s_buz_enable;
}

void SignalUI_TriggerLetter(CamLetter_t letter)
{
	switch (letter)
	{
		case CAM_LETTER_A: SignalUI_Trigger(SIG_EVT_LETTER_A, 0); break;
		case CAM_LETTER_B: SignalUI_Trigger(SIG_EVT_LETTER_B, 0); break;
		case CAM_LETTER_C: SignalUI_Trigger(SIG_EVT_LETTER_C, 0); break;
		case CAM_LETTER_D: SignalUI_Trigger(SIG_EVT_LETTER_D, 0); break;
		default:           SignalUI_Trigger(SIG_EVT_ERROR, 0);    break;
	}
}

void SignalUI_Trigger(SignalEvent_t evt, uint8_t param)
{
	uint8_t i;

	SignalUI_ClearPattern();
	s_bg_tick = 0;

	switch (evt)
	{
		case SIG_EVT_STANDBY:
			s_led_bg = LED_BG_SLOW_BREATH;
			LED_OFF();
			break;

		case SIG_EVT_TASK_SELECT:
		{
			uint8_t n = param;
			if (n < 1U) n = 1U;
			if (n > 5U) n = 5U;
			s_led_bg = LED_BG_SLOW_BREATH;
			for (i = 0; i < n; i++)
			{
				s_steps[i].on_ticks = 6U;   /* 60ms */
				s_steps[i].off_ticks = 8U;  /* 80ms */
			}
			SignalUI_StartPattern(n, 1U);
			break;
		}

		case SIG_EVT_START:
			s_led_bg = LED_BG_SOLID_ON;
			s_steps[0].on_ticks = 18U;      /* 180ms */
			s_steps[0].off_ticks = 4U;
			SignalUI_StartPattern(1U, 0U);
			LED_ON();
			break;

		case SIG_EVT_RECOGNIZING:
			s_led_bg = LED_BG_SCAN_FAST;
			break;

		case SIG_EVT_LETTER_A:
			s_led_bg = LED_BG_SOLID_ON;
			s_steps[0].on_ticks = 16U;      /* 1 beep: 160ms */
			s_steps[0].off_ticks = 12U;
			SignalUI_StartPattern(1U, 1U);
			break;

		case SIG_EVT_LETTER_B:
			s_led_bg = LED_BG_SOLID_ON;
			for (i = 0; i < 2U; i++)        /* 2 beeps: 140ms on / 120ms off */
			{
				s_steps[i].on_ticks = 14U;
				s_steps[i].off_ticks = 12U;
			}
			SignalUI_StartPattern(2U, 1U);
			break;

		case SIG_EVT_LETTER_C:
			s_led_bg = LED_BG_SOLID_ON;
			for (i = 0; i < 3U; i++)        /* 3 beeps: 120ms on / 110ms off */
			{
				s_steps[i].on_ticks = 12U;
				s_steps[i].off_ticks = 11U;
			}
			SignalUI_StartPattern(3U, 1U);
			break;

		case SIG_EVT_LETTER_D:
			s_led_bg = LED_BG_SOLID_ON;
			for (i = 0; i < 4U; i++)        /* 4 beeps: 110ms on / 100ms off */
			{
				s_steps[i].on_ticks = 11U;
				s_steps[i].off_ticks = 10U;
			}
			SignalUI_StartPattern(4U, 1U);
			break;

		case SIG_EVT_MAG_PICK:
			/* Short-Long (.-) = Electromagnet latched! */
			s_led_bg = LED_BG_SOLID_ON;
			s_steps[0].on_ticks = 8U;       /* 80ms */
			s_steps[0].off_ticks = 8U;      /* 80ms */
			s_steps[1].on_ticks = 22U;      /* 220ms */
			s_steps[1].off_ticks = 6U;
			SignalUI_StartPattern(2U, 1U);
			break;

		case SIG_EVT_MAG_DROP:
			/* Long-Short (-.) = Electromagnet released! */
			s_led_bg = LED_BG_SOLID_ON;
			s_steps[0].on_ticks = 22U;      /* 220ms */
			s_steps[0].off_ticks = 8U;      /* 80ms */
			s_steps[1].on_ticks = 8U;       /* 80ms */
			s_steps[1].off_ticks = 6U;
			SignalUI_StartPattern(2U, 1U);
			break;

		case SIG_EVT_ARRIVE_DONE:
			/* Victory Long-Short-Short (-..) */
			s_led_bg = LED_BG_DONE_HEARTBEAT;
			s_steps[0].on_ticks = 50U;      /* 500ms */
			s_steps[0].off_ticks = 12U;
			s_steps[1].on_ticks = 10U;      /* 100ms */
			s_steps[1].off_ticks = 10U;
			s_steps[2].on_ticks = 10U;      /* 100ms */
			s_steps[2].off_ticks = 10U;
			SignalUI_StartPattern(3U, 1U);
			break;

		case SIG_EVT_ERROR:
			/* 5 rapid chirps */
			s_led_bg = LED_BG_ERR_STROBE;
			for (i = 0; i < 5U; i++)
			{
				s_steps[i].on_ticks = 7U;
				s_steps[i].off_ticks = 7U;
			}
			SignalUI_StartPattern(5U, 1U);
			break;

		default:
			s_led_bg = LED_BG_OFF;
			LED_OFF();
			break;
	}
}

void SignalUI_Tick10ms(void)
{
	/* 1. Drive foreground buzzer + synced LED pulse pattern */
	if (s_step_idx < s_step_cnt)
	{
		if (s_step_rem > 0U)
		{
			s_step_rem--;
		}

		if (s_step_rem == 0U)
		{
			if (s_in_on)
			{
				s_in_on = 0U;
				Buzzer_OFF();
				if (s_sync_led)
				{
					LED_OFF();
				}
				s_step_rem = s_steps[s_step_idx].off_ticks;
				if (s_step_rem == 0U)
				{
					s_step_idx++;
					if (s_step_idx < s_step_cnt)
					{
						s_in_on = 1U;
						s_step_rem = s_steps[s_step_idx].on_ticks;
						if (s_buz_enable) Buzzer_ON();
						if (s_sync_led)   LED_ON();
					}
				}
			}
			else
			{
				s_step_idx++;
				if (s_step_idx < s_step_cnt)
				{
					s_in_on = 1U;
					s_step_rem = s_steps[s_step_idx].on_ticks;
					if (s_buz_enable) Buzzer_ON();
					if (s_sync_led)   LED_ON();
				}
				else
				{
					Buzzer_OFF();
				}
			}
		}

		if (s_sync_led && (s_step_idx < s_step_cnt))
		{
			return;
		}
	}

	/* 2. Background LED state indicator (runs when synced foreground burst is idle) */
	s_bg_tick++;
	switch (s_led_bg)
	{
		case LED_BG_OFF:
			LED_OFF();
			break;

		case LED_BG_SOLID_ON:
			LED_ON();
			break;

		case LED_BG_SLOW_BREATH:
			if (s_bg_tick >= 200U) s_bg_tick = 0;
			if (s_bg_tick < 20U)   LED_ON();
			else                   LED_OFF();
			break;

		case LED_BG_SCAN_FAST:
			if (s_bg_tick >= 20U)  s_bg_tick = 0;
			if (s_bg_tick < 10U)   LED_ON();
			else                   LED_OFF();
			break;

		case LED_BG_DONE_HEARTBEAT:
			if (s_bg_tick >= 145U) s_bg_tick = 0;
			if ((s_bg_tick < 15U) || ((s_bg_tick >= 30U) && (s_bg_tick < 45U)))
			{
				LED_ON();
			}
			else
			{
				LED_OFF();
			}
			break;

		case LED_BG_ERR_STROBE:
			if (s_bg_tick >= 10U)  s_bg_tick = 0;
			if (s_bg_tick < 5U)    LED_ON();
			else                   LED_OFF();
			break;

		default:
			LED_OFF();
			break;
	}
}

uint8_t SignalUI_IsPatternBusy(void)
{
	return (s_step_idx < s_step_cnt) ? 1U : 0U;
}

static void SignalUI_OLED_ShowTime(uint8_t line, uint8_t col, uint32_t ticks_10ms)
{
	uint32_t sec = ticks_10ms / 100U;
	uint32_t tenth = (ticks_10ms % 100U) / 10U;
	if (sec > 99U)
	{
		sec = 99U;
		tenth = 9U;
	}
	OLED_ShowNum(line, col, sec, 2);
	OLED_ShowChar(line, (uint8_t)(col + 2U), '.');
	OLED_ShowChar(line, (uint8_t)(col + 3U), (char)('0' + tenth));
	OLED_ShowChar(line, (uint8_t)(col + 4U), 's');
}

static void SignalUI_OLED_ShowSigned2(uint8_t line, uint8_t col, int8_t val)
{
	uint32_t av;
	if (val < 0)
	{
		OLED_ShowChar(line, col, '-');
		av = (uint32_t)(-(int16_t)val);
	}
	else
	{
		OLED_ShowChar(line, col, '+');
		av = (uint32_t)val;
	}
	OLED_ShowNum(line, (uint8_t)(col + 1U), av, 2);
}

void SignalUI_OLED_DrawStandby(uint8_t task_id, const char *task_tag,
                               CamLetter_t mock_c1, CamLetter_t mock_c2,
                               uint8_t f8_mask, uint8_t r4_mask,
                               uint16_t extra_ticks,
                               uint16_t auto_rem_ticks, uint8_t buzzer_en)
{
	/* Row 1: "T1:E-PARK  [STB]" (16 chars) */
	OLED_ShowString(1, 1, "T");
	OLED_ShowChar(1, 2, (char)('0' + (task_id % 10U)));
	OLED_ShowChar(1, 3, ':');
	OLED_ShowString(1, 4, task_tag);      /* 7 chars */
	OLED_ShowString(1, 11, buzzer_en ? " [STB]" : " [MUT]");

	/* Row 2: "F:00000000 R0000" (16 chars) */
	OLED_ShowString(2, 1, "F:");
	OLED_ShowBinNum(2, 3, f8_mask, 8);
	OLED_ShowString(2, 11, " R");
	OLED_ShowBinNum(2, 13, r4_mask, 4);

	/* Row 3:
	 *   T1      : "E:150  TRIM:+07 " (independent E-zone depth + global motor trim)
	 *   T3/T4/T5: "Z:020  TRIM:+07 " (independent A/B/C/D post-rear depth + global motor trim)
	 *   T2      : "CAM:B12/13 T:+07" (camera interface + global motor trim)
	 */
	if ((task_id == 1U) || (task_id >= 3U))
	{
		OLED_ShowString(3, 1, (task_id == 1U) ? "E:" : "Z:");
		OLED_ShowNum(3, 3, (uint32_t)extra_ticks, 3);
		OLED_ShowString(3, 6, "  TRIM:");
		SignalUI_OLED_ShowSigned2(3, 13, robot_get_right_trim());
		OLED_ShowChar(3, 16, ' ');
		(void)mock_c1;
		(void)mock_c2;
	}
	else
	{
#if (CAMERA_BACKEND_MODE == CAMERA_BACKEND_SOFTUART_PB12_PB13)
		/* "CAM:B12/13 T:+07" (16 chars) */
		OLED_ShowString(3, 1, "CAM:B12/13 T:");
		SignalUI_OLED_ShowSigned2(3, 14, robot_get_right_trim());
		(void)mock_c1;
		(void)mock_c2;
#elif (CAMERA_BACKEND_MODE == CAMERA_BACKEND_USART3)
		/* "CAM:USART3 T:+07" (16 chars) */
		OLED_ShowString(3, 1, "CAM:USART3 T:");
		SignalUI_OLED_ShowSigned2(3, 14, robot_get_right_trim());
		(void)mock_c1;
		(void)mock_c2;
#else
		OLED_ShowString(3, 1, "CAM:MOCK C1");
		OLED_ShowChar(3, 12, Camera_LetterToChar(mock_c1));
		OLED_ShowString(3, 13, " C2");
		OLED_ShowChar(3, 16, Camera_LetterToChar(mock_c2));
#endif
	}

	/* Row 4: countdown or prompt */
	if (auto_rem_ticks > 0U)
	{
		OLED_ShowString(4, 1, "AUTO GO IN ");
		SignalUI_OLED_ShowTime(4, 12, (uint32_t)auto_rem_ticks);
	}
	else
	{
		OLED_ShowString(4, 1, "S1/PLAY=GO 0=STP");
	}
}

void SignalUI_OLED_DrawPhase(uint8_t task_id, const char *phase_str,
                             CamLetter_t c1, CamLetter_t c2,
                             uint8_t mag_on, uint32_t elapsed_ticks)
{
	/* Row 1: "T3 [RUN ] 00.0s " */
	OLED_ShowString(1, 1, "T");
	OLED_ShowChar(1, 2, (char)('0' + (task_id % 10U)));
	OLED_ShowString(1, 3, " [RUN ] ");
	SignalUI_OLED_ShowTime(1, 11, elapsed_ticks);
	OLED_ShowChar(1, 16, ' ');

	/* Row 2: Phase name (16 chars padded) */
	OLED_ShowString(2, 1, phase_str);

	/* Row 3: "C1:A  C2:D  M:ON" */
	OLED_ShowString(3, 1, "C1:");
	OLED_ShowChar(3, 4, Camera_LetterToChar(c1));
	OLED_ShowString(3, 5, "  C2:");
	OLED_ShowChar(3, 10, Camera_LetterToChar(c2));
	OLED_ShowString(3, 11, mag_on ? " M:ON " : " M:OFF");

	/* Row 4: E-stop hint */
	OLED_ShowString(4, 1, "STOP: BTN / '0' ");
}

void SignalUI_OLED_DrawLetterBanner(uint8_t stage_id, CamLetter_t letter,
                                    uint32_t elapsed_ticks)
{
	char ch = Camera_LetterToChar(letter);

	OLED_ShowString(1, 1, (stage_id == 2U) ? "== CARD 2 OK! ==" : "== CARD 1 OK! ==");
	OLED_ShowString(2, 1, "  TARGET: [ ");
	OLED_ShowChar(2, 13, ch);
	OLED_ShowString(2, 14, " ] ");
	OLED_ShowString(3, 1, "BEEP x");
	OLED_ShowChar(3, 7, (char)('0' + (uint8_t)letter));
	OLED_ShowString(3, 8, "  T:");
	SignalUI_OLED_ShowTime(3, 12, elapsed_ticks);
	OLED_ShowString(4, 1, "                ");
}

void SignalUI_OLED_DrawDone(uint8_t task_id, char zone_char,
                            CamLetter_t c1, CamLetter_t c2,
                            uint32_t elapsed_ticks)
{
	OLED_ShowString(1, 1, "*** T");
	OLED_ShowChar(1, 6, (char)('0' + (task_id % 10U)));
	OLED_ShowString(1, 7, " DONE! ***");

	if (task_id == 2U)
	{
		OLED_ShowString(2, 1, "  TARGET: [ ");
		OLED_ShowChar(2, 13, zone_char);
		OLED_ShowString(2, 14, " ] ");

		OLED_ShowString(3, 1, "BEEP x");
		OLED_ShowChar(3, 7, (char)('0' + (uint8_t)c1));
		OLED_ShowString(3, 8, "  T:");
		SignalUI_OLED_ShowTime(3, 12, elapsed_ticks);
	}
	else
	{
		OLED_ShowString(2, 1, "ZONE:[");
		OLED_ShowChar(2, 7, zone_char);
		OLED_ShowString(2, 8, "] T:");
		SignalUI_OLED_ShowTime(2, 12, elapsed_ticks);

		OLED_ShowString(3, 1, "C1:");
		OLED_ShowChar(3, 4, Camera_LetterToChar(c1));
		OLED_ShowString(3, 5, " -> C2:");
		OLED_ShowChar(3, 12, Camera_LetterToChar(c2));
		OLED_ShowString(3, 13, "    ");
	}

	OLED_ShowString(4, 1, "PRESS/s: STANDBY");
}

void SignalUI_OLED_DrawError(uint8_t task_id, const char *reason_str)
{
	OLED_ShowString(1, 1, "!! T");
	OLED_ShowChar(1, 5, (char)('0' + (task_id % 10U)));
	OLED_ShowString(1, 6, " FAULT/STOP");
	OLED_ShowString(2, 1, reason_str);
	OLED_ShowString(3, 1, "MOTORS/MAG: OFF ");
	OLED_ShowString(4, 1, "PRESS/s: RESET  ");
}
