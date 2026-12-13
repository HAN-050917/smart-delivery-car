#include "stm32f10x.h"
#include "TaskConfig.h"
#include "Competition.h"
#include "Delay.h"
#include "Timer.h"
#include "robot.h"
#include "Electromagnet.h"
#include "OLED.h"
#include "Serial.h"
#include "SignalUI.h"
#include "IrRemote.h"
#include "Camera.h"

/* =========================================================================
 * Application Mode Switch:
 *   1 (APP_MODE_TASK2_TEST): Dedicated Basic Task 2 (Camera ABCD Recognition)
 *                            Test Firmware with live PB12/PB13 SoftUART RX/TX
 *                            diagnostics, 1-press rescan & optional AUTO loop!
 *   0 (Full 5-Task Car)    : Full SECE B-Problem 5-Task Competition Firmware.
 * ========================================================================= */
#ifndef APP_MODE_TASK2_TEST
#define APP_MODE_TASK2_TEST         0
#endif

#if (APP_MODE_TASK2_TEST == 1)

#define T2_SCAN_TIMEOUT_TICKS       1400U   /* 14.0s (< 15s Basic Task 2 limit) */
#define T2_AUTO_NEXT_DELAY_TICKS    250U    /* 2.5s pause between scans in AUTO mode */
#define T2_BTN_DEBOUNCE_TICKS       3U
#define T2_BTN_LONG_TICKS           80U     /* 0.8s long press on S1 toggles ONCE/AUTO */

typedef enum
{
	T2_ST_STANDBY = 0,
	T2_ST_SCANNING,
	T2_ST_DONE,
	T2_ST_TIMEOUT
} T2TestState_t;

static void T2_OLED_ShowTime(uint8_t line, uint8_t col, uint32_t ticks_10ms)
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

static void T2_OLED_ShowHex2(uint8_t line, uint8_t col, uint8_t val)
{
	static const char hex[] = "0123456789ABCDEF";
	OLED_ShowChar(line, col, hex[(val >> 4) & 0x0FU]);
	OLED_ShowChar(line, (uint8_t)(col + 1U), hex[val & 0x0FU]);
}

static void T2_Serial_SendHex2(uint8_t val)
{
	static const char hex[] = "0123456789ABCDEF";
	Serial_SendByte((uint8_t)hex[(val >> 4) & 0x0FU]);
	Serial_SendByte((uint8_t)hex[val & 0x0FU]);
}

static void T2_S1_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
}

static void T2_PrintHelp(uint8_t auto_loop)
{
	Serial_SendString("\r\n=================================================\r\n");
	Serial_SendString("  SECE B-Problem: Dedicated Task 2 Test Firmware\r\n");
	Serial_SendString("=================================================\r\n");
	Serial_SendString("Camera : ");
	Serial_SendString(Camera_BackendName());
	Serial_SendString("\r\nOLED   : " OLED_PIN_DESC_STR " | Motors=LOCKED | Magnet=OFF\r\n");
	Serial_SendString("Mode   : ");
	Serial_SendString(auto_loop ? "AUTO (Continuous 2.5s loop)\r\n"
	                            : "ONCE (Official Task 2 single-shot)\r\n");
	Serial_SendString("S1(A15): Short=Scan/Stop/Rescan | Long(0.8s)=ONCE<->AUTO\r\n");
	Serial_SendString("IR(PA8): PLAY=Scan/Stop | 0/NEXT=Stop | CH+/CH-=Mode | EQ=Mute\r\n");
	Serial_SendString("         6/7/8/9 = Simulate A/B/C/D signal test\r\n");
	Serial_SendString("UART1  : 's'=Scan/Rescan | '0'=Stop | 'c'=Mode | 'm'=Mute | 'a'..'d'=Sim\r\n");
}

static void T2_DrawOLED(T2TestState_t st, uint8_t auto_loop,
                        CamLetter_t last_letter, uint8_t last_conf,
                        uint16_t elapsed_ticks, uint16_t pass_cnt)
{
	uint32_t tx_n = Camera_GetTxCmdCount();
	uint32_t rx_n = Camera_GetRxByteCount();
	uint32_t ok_n = Camera_GetValidFrameCount();
	uint8_t  raw  = Camera_GetLastRawByte();

	if (tx_n > 999U) tx_n = 999U;
	if (rx_n > 999U) rx_n = 999U;
	if (ok_n > 999U) ok_n = 999U;

	if (st == T2_ST_STANDBY)
	{
		OLED_ShowString(1, 1, auto_loop ? "T2 TEST  [AUTO] " : "T2 TEST  [ONCE] ");

		OLED_ShowString(2, 1, "LAST:[");
		OLED_ShowChar(2, 7, Camera_LetterToChar(last_letter));
		OLED_ShowString(2, 8, "] C:");
		OLED_ShowNum(2, 12, (uint32_t)last_conf, 3);
		OLED_ShowString(2, 15, "% ");

		OLED_ShowString(3, 1, "TX:");
		OLED_ShowNum(3, 4, tx_n, 3);
		OLED_ShowString(3, 7, " RX:");
		OLED_ShowNum(3, 11, rx_n, 3);
		OLED_ShowString(3, 14, "   ");

		OLED_ShowString(4, 1, "S1/PLAY=GO L=MOD");
	}
	else if (st == T2_ST_SCANNING)
	{
		OLED_ShowString(1, 1, "T2 SCAN  ");
		T2_OLED_ShowTime(1, 10, (uint32_t)elapsed_ticks);
		OLED_ShowString(1, 15, "  ");

		OLED_ShowString(2, 1, "TX:");
		OLED_ShowNum(2, 4, tx_n, 3);
		OLED_ShowString(2, 7, " RX:");
		OLED_ShowNum(2, 11, rx_n, 3);
		OLED_ShowString(2, 14, "   ");

		OLED_ShowString(3, 1, "RAW:0x");
		T2_OLED_ShowHex2(3, 7, raw);
		OLED_ShowString(3, 9, " OK:");
		OLED_ShowNum(3, 13, ok_n, 3);
		OLED_ShowChar(3, 16, ' ');

		OLED_ShowString(4, 1, "S1/PLAY/0 = STOP");
	}
	else if (st == T2_ST_DONE)
	{
		OLED_ShowString(1, 1, "== T2 OK! #");
		OLED_ShowNum(1, 12, (uint32_t)(pass_cnt % 1000U), 3);
		OLED_ShowString(1, 15, "==");

		OLED_ShowString(2, 1, "  TARGET: [ ");
		OLED_ShowChar(2, 13, Camera_LetterToChar(last_letter));
		OLED_ShowString(2, 14, " ] ");

		OLED_ShowString(3, 1, "BEEP x");
		OLED_ShowChar(3, 7, (char)('0' + (uint8_t)last_letter));
		OLED_ShowString(3, 8, "  T:");
		T2_OLED_ShowTime(3, 12, (uint32_t)elapsed_ticks);

		OLED_ShowString(4, 1, auto_loop ? "AUTO NEXT...    " : "S1/PLAY=RESCAN  ");
	}
	else /* T2_ST_TIMEOUT */
	{
		OLED_ShowString(1, 1, "!! T2 TIMEOUT !!");

		OLED_ShowString(2, 1, "TX:");
		OLED_ShowNum(2, 4, tx_n, 3);
		OLED_ShowString(2, 7, " RX:");
		OLED_ShowNum(2, 11, rx_n, 3);
		OLED_ShowString(2, 14, "   ");

		OLED_ShowString(3, 1, "RAW:0x");
		T2_OLED_ShowHex2(3, 7, raw);
		OLED_ShowString(3, 9, " OK:");
		OLED_ShowNum(3, 13, ok_n, 3);
		OLED_ShowChar(3, 16, ' ');

		OLED_ShowString(4, 1, auto_loop ? "AUTO RETRY...   " : "S1/PLAY=RETRY   ");
	}
}

static void Task2Test_Run(void)
{
	T2TestState_t st = T2_ST_STANDBY;
	uint8_t       oled_ok = 0;
	uint8_t       auto_loop = 0;
	CamLetter_t   last_letter = CAM_LETTER_NONE;
	uint8_t       last_conf = 0;
	uint16_t      last_elapsed = 0;
	uint16_t      pass_cnt = 0;
	uint16_t      hold_ticks = 0;

	uint16_t      btn_ticks = 0;
	uint8_t       btn_wait_rel = 0;
	uint8_t       ui_div = 0;
	uint8_t       oled_dirty = 1U;
	uint8_t       ir_cmd = 0;
	uint32_t      prev_rx_cnt = 0;

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	Electromagnet_Init();         /* PA12 OFF */
	robot_Init();                 /* TIM4 motors locked 0,0 */
	SignalUI_Init();              /* PB0 buzzer + PC13 LED */
	T2_S1_Init();                 /* PA15 S1 button (JTAG off, SWD kept) */
	Serial_Init(115200);          /* PA9/PA10 debug UART1 */
	oled_ok = OLED_Init();        /* PB10/PB11 OLED */
	Camera_Init();                /* PB12(TX)/PB13(RX) 9600 SoftUART */
	IrRemote_Init();              /* PA8 NEC IR remote */
	Timer2_Init();                /* 10ms real-time tick */

	SignalUI_Trigger(SIG_EVT_TASK_SELECT, 2U);
	T2_PrintHelp(auto_loop);
	Serial_SendString(oled_ok ? "OLED (" OLED_PIN_DESC_STR "): ACK OK\r\n"
	                          : "OLED (" OLED_PIN_DESC_STR "): NO ACK\r\n");

	while (1)
	{
		uint8_t req_start_stop = 0;
		uint8_t req_abort = 0;
		uint8_t req_toggle_mode = 0;

		/* 1. Poll UART1 debug commands */
		while (Serial_HasRxByte())
		{
			uint8_t ch = Serial_ReadByte();
			if (ch == 's' || ch == 'S' || ch == 'g' || ch == 'G')
			{
				req_start_stop = 1U;
			}
			else if (ch == '0' || ch == 'x' || ch == 'X')
			{
				req_abort = 1U;
			}
			else if (ch == 'c' || ch == 'C')
			{
				req_toggle_mode = 1U;
			}
			else if (ch == 'm' || ch == 'M')
			{
				SignalUI_SetBuzzerEnable(SignalUI_GetBuzzerEnable() ? 0U : 1U);
				Serial_SendString(SignalUI_GetBuzzerEnable() ? "Buzzer: ON\r\n" : "Buzzer: MUTED\r\n");
			}
			else if (ch == 'a' || ch == 'b' || ch == 'd' ||
			         ch == 'A' || ch == 'B' || ch == 'D')
			{
				CamLetter_t l = Camera_CharToLetter(ch);
				if (st == T2_ST_SCANNING)
				{
					Camera_InjectLetter(l);
					Serial_SendString("[UART SIM INJECT] ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
				else
				{
					SignalUI_TriggerLetter(l);
					Serial_SendString("[SIGNAL TEST] ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
			}
			else if (ch == '?')
			{
				T2_PrintHelp(auto_loop);
			}
		}

		/* 2. Poll IR Remote (PA8) */
		if (IrRemote_PopKey(&ir_cmd))
		{
			if (ir_cmd == IR_KEY_PLAY)
			{
				req_start_stop = 1U;
			}
			else if (ir_cmd == IR_KEY_0 || ir_cmd == IR_KEY_NEXT)
			{
				req_abort = 1U;
			}
			else if (ir_cmd == IR_KEY_CH_PLUS || ir_cmd == IR_KEY_CH_MINUS)
			{
				req_toggle_mode = 1U;
			}
			else if (ir_cmd == IR_KEY_EQ)
			{
				SignalUI_SetBuzzerEnable(SignalUI_GetBuzzerEnable() ? 0U : 1U);
				Serial_SendString(SignalUI_GetBuzzerEnable() ? "Buzzer: ON\r\n" : "Buzzer: MUTED\r\n");
			}
			else if (ir_cmd == IR_KEY_6 || ir_cmd == IR_KEY_7 ||
			         ir_cmd == IR_KEY_8 || ir_cmd == IR_KEY_9)
			{
				CamLetter_t l = (ir_cmd == IR_KEY_6) ? CAM_LETTER_A :
				                (ir_cmd == IR_KEY_7) ? CAM_LETTER_B :
				                (ir_cmd == IR_KEY_8) ? CAM_LETTER_C : CAM_LETTER_D;
				if (st == T2_ST_SCANNING)
				{
					Camera_InjectLetter(l);
					Serial_SendString("[IR SIM INJECT] ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
				else
				{
					SignalUI_TriggerLetter(l);
					Serial_SendString("[IR SIGNAL TEST] ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
			}
		}

		/* 3. Fixed 10ms real-time tick */
		if (g_track_tick_flag)
		{
			g_track_tick_flag = 0;

			robot_set_motor(0, 0);
			SignalUI_Tick10ms();
			Camera_Tick10ms();
			IrRemote_Tick10ms();

			/* 3a. Poll S1 button (PA15) */
			if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == Bit_RESET)
			{
				if (btn_ticks < 1000U) btn_ticks++;
				if ((!btn_wait_rel) && (st != T2_ST_SCANNING) && (btn_ticks >= T2_BTN_LONG_TICKS))
				{
					btn_wait_rel = 1U;
					req_toggle_mode = 1U;
				}
				else if ((!btn_wait_rel) && (st == T2_ST_SCANNING) && (btn_ticks >= T2_BTN_DEBOUNCE_TICKS))
				{
					btn_wait_rel = 1U;
					req_abort = 1U;
				}
			}
			else
			{
				if ((!btn_wait_rel) && (btn_ticks >= T2_BTN_DEBOUNCE_TICKS))
				{
					req_start_stop = 1U;
				}
				btn_ticks = 0;
				btn_wait_rel = 0;
			}

			/* 3b. Handle mode toggle / abort / start-rescan actions */
			if (req_toggle_mode)
			{
				auto_loop = auto_loop ? 0U : 1U;
				SignalUI_Trigger(SIG_EVT_TASK_SELECT, auto_loop ? 2U : 1U);
				oled_dirty = 1U;
				Serial_SendString(auto_loop ? ">>> MODE: AUTO LOOP (2.5s) <<<\r\n"
				                            : ">>> MODE: ONCE (Official Task 2) <<<\r\n");
			}

			if (req_abort)
			{
				Camera_Cancel();
				st = T2_ST_STANDBY;
				hold_ticks = 0;
				SignalUI_Trigger(SIG_EVT_STANDBY, 0);
				oled_dirty = 1U;
				Serial_SendString(">>> STOP -> STANDBY <<<\r\n");
			}
			else if (req_start_stop)
			{
				if (st == T2_ST_SCANNING)
				{
					Camera_Cancel();
					st = T2_ST_STANDBY;
					hold_ticks = 0;
					SignalUI_Trigger(SIG_EVT_STANDBY, 0);
					oled_dirty = 1U;
					Serial_SendString(">>> CANCELLED -> STANDBY <<<\r\n");
				}
				else
				{
					/* One-press start from STANDBY, DONE, or TIMEOUT! */
					Camera_RequestRecognize(1U, T2_SCAN_TIMEOUT_TICKS);
					st = T2_ST_SCANNING;
					hold_ticks = 0;
					SignalUI_Trigger(SIG_EVT_RECOGNIZING, 0);
					oled_dirty = 1U;
					Serial_SendString("\r\n>>> START TASK 2 SCAN (PB12 TX -> OpenMV) <<<\r\n");
				}
			}

			/* 3c. Log any newly received raw byte on PB13 to UART1 for instant debugging */
			{
				uint32_t cur_rx = Camera_GetRxByteCount();
				if (cur_rx != prev_rx_cnt)
				{
					prev_rx_cnt = cur_rx;
					Serial_SendString("[PB13 RX #");
					Serial_SendSignedInt((int32_t)cur_rx);
					Serial_SendString("] 0x");
					T2_Serial_SendHex2(Camera_GetLastRawByte());
					Serial_SendString("\r\n");
				}
			}

			/* 3d. Check Camera recognition state */
			if (st == T2_ST_SCANNING)
			{
				CamState_t cs = Camera_GetState();
				if (cs == CAM_ST_READY)
				{
					last_letter  = Camera_GetResult();
					last_conf    = Camera_GetConfidence();
					last_elapsed = Camera_GetElapsedTicks();
					pass_cnt++;
					hold_ticks   = 0;
					st           = T2_ST_DONE;
					oled_dirty   = 1U;

					SignalUI_TriggerLetter(last_letter);
					Serial_SendString("*** TASK 2 RECOGNIZED: [ ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(last_letter));
					Serial_SendString(" ] Conf=");
					Serial_SendSignedInt((int32_t)last_conf);
					Serial_SendString("% Time=");
					Serial_SendSignedInt((int32_t)(last_elapsed / 100U));
					Serial_SendString(".");
					Serial_SendByte((uint8_t)('0' + ((last_elapsed % 100U) / 10U)));
					Serial_SendString("s ***\r\n");
				}
				else if (cs == CAM_ST_TIMEOUT)
				{
					last_elapsed = Camera_GetElapsedTicks();
					hold_ticks   = 0;
					st           = T2_ST_TIMEOUT;
					oled_dirty   = 1U;

					SignalUI_Trigger(SIG_EVT_ERROR, 0);
					Serial_SendString("!!! TASK 2 TIMEOUT (TX=");
					Serial_SendSignedInt((int32_t)Camera_GetTxCmdCount());
					Serial_SendString(" RX=");
					Serial_SendSignedInt((int32_t)Camera_GetRxByteCount());
					Serial_SendString(") !!!\r\n");
				}
			}
			else if ((st == T2_ST_DONE || st == T2_ST_TIMEOUT) && auto_loop)
			{
				if (!SignalUI_IsPatternBusy())
				{
					hold_ticks++;
					if (hold_ticks >= T2_AUTO_NEXT_DELAY_TICKS)
					{
						Camera_RequestRecognize(1U, T2_SCAN_TIMEOUT_TICKS);
						st = T2_ST_SCANNING;
						hold_ticks = 0;
						SignalUI_Trigger(SIG_EVT_RECOGNIZING, 0);
						oled_dirty = 1U;
						Serial_SendString("\r\n>>> [AUTO] NEXT SCAN <<<\r\n");
					}
				}
			}

			/* 3e. Refresh OLED at ~5 Hz (car is stationary so zero PID impact!) */
			ui_div++;
			if (oled_dirty || (ui_div >= 20U))
			{
				uint16_t show_t = (st == T2_ST_SCANNING) ? Camera_GetElapsedTicks() : last_elapsed;
				ui_div = 0;
				oled_dirty = 0;
				T2_DrawOLED(st, auto_loop, last_letter, last_conf, show_t, pass_cnt);
			}
		}
	}
}
#endif /* APP_MODE_TASK2_TEST */

int main(void)
{
#if (APP_MODE_TASK2_TEST == 1)
	Task2Test_Run();
#else
	Competition_Run();
#endif
	while (1)
	{
	}
}
