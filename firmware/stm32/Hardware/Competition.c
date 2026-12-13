#include "Competition.h"
#include "../Task5/Task5.h"
#include "Delay.h"
#include "Timer.h"
#include "robot.h"
#include "Irtracking8.h"
#include "Electromagnet.h"
#include "OLED.h"
#include "Serial.h"
#include "SignalUI.h"
#include "IrRemote.h"

/* =========================================================================
 * Physical Button Pin Mapping
 *   REAR_IR4_PIN_SCHEME == 0 (PA15 used by Rear4 X1):
 *     Optional external buttons (active LOW, internal pull-up):
 *       PB15 = Start / Emergency Stop
 *       PB14 = Select Next Task (1 -> 2 -> 3 -> 4 -> 5 -> 1)
 *   REAR_IR4_PIN_SCHEME == 1 (PB14/PB15 used by Rear4 X1/X2, PA15 is FREE!):
 *     Baseboard S1 button (PA15, active LOW):
 *       Short press         = Start / Emergency Stop
 *       Long press (>=0.8s) = Select Next Task (in standby)
 * ========================================================================= */
#define COMP_BTN_DEBOUNCE_TICKS     3U
#define COMP_BTN_LONG_TICKS         80U

typedef enum
{
	MST_STANDBY = 0,
	MST_START_COUNTDOWN,

	/* Recognition & announcement */
	MST_SCAN_CARD1,
	MST_SHOW_CARD1,

	/* Start S pickup (Task 4) */
	MST_START_PICK_ADV,
	MST_START_PICK_BRAKE,
	MST_START_PICK_HOLD,

	/* Task 1: E-zone parking (Stop on T_main -> Simultaneous Pure-Straight Launch into E) */
	MST_T1_TO_TMAIN,
	MST_T1_TMAIN_STOP,
	MST_T1_STRAIGHT_REAR4,
	MST_T1_STRAIGHT_EXTRA,

	/* Leg 1 navigation: S -> T_main -> Y_1 -> Target 1 */
	MST_LEG1_TO_TMAIN,
	MST_LEG1_TMAIN_NUDGE,
	MST_LEG1_TMAIN_TURN90,
	MST_LEG1_TURN90_BRAKE,

	/* Shared Spine -> Y-fork (Closed-Loop 60-deg Turn) -> Branch -> Stop-bar navigation */
	MST_SPINE_TO_YFORK,
	MST_YFORK_NUDGE,
	MST_YFORK_TURN60,
	MST_YFORK_BRAKE,
	MST_BRANCH_TO_STOPBAR,

	/* Task 3: whole-car over stop-bar parking */
	MST_T3_PARK_CROSS,
	MST_T3_PARK_EXTRA,

	/* Unload sequence (Task 4 final) */
	MST_UNLOAD_ENTRY,
	MST_UNLOAD_BRAKE_DROP,
	MST_UNLOAD_SETTLE,
	MST_UNLOAD_BACKOFF,

	MST_TASK5_ACTIVE,          /* Task5/ owns this mission until done, error or abort. */

	/* Terminal states */
	MST_DONE,
	MST_ERROR
} MissionState_t;

typedef struct
{
	CompTask_t          task;
	MissionState_t      state;
	CamLetter_t         card1;
	CamLetter_t         card2;
	CamLetter_t         active_dest;        /* Current navigation destination */
	CompStartRoute_t    leg1_route;

	uint32_t            mission_ticks;      /* Total elapsed ticks since Start */
	uint32_t            state_ticks;        /* Ticks spent in current state */

	/* Sensor edge / latch helpers */
	uint8_t             f_latch_mask;
	uint8_t             f_latch_age;
	uint8_t             r_latch_mask;
	uint8_t             r_latch_age;
	uint8_t             debounce_cnt;
	uint8_t             sub_flag;           /* Stage sub-flag (e.g. rear saw stop-bar) */
	uint8_t             yfork_clear_cnt;
	uint16_t            spine_total_ticks;  /* Cumulative spine ticks (preserved across false-alarm aborts!) */
	uint8_t             front_white_cnt;    /* Counts all-white front ticks (verifies real T_main / stop-bar!) */
	uint8_t             front_line_cnt;     /* Counts continuous narrow-line ticks (aborts false T_main/bar!) */
	uint8_t             scan_retry_cnt;

	const char         *err_reason;
	uint16_t            t1_extra_ticks;     /* Task 1 ONLY: E-zone extra advance ticks (VOL+/VOL- +/-10) */
	uint16_t            zone_extra_ticks;   /* Tasks 3/4 ONLY: A/B/C/D post-rear extra ticks ~3cm (VOL+/VOL- +/-5) */
	uint8_t             oled_dirty;
} MissionCtx_t;

static MissionCtx_t s_ctx;

/* =========================================================================
 * Pure Route Planning Logic (Verified against 170cm x 320cm map geometry)
 * ========================================================================= */
uint8_t Comp_PlanFromStart(CamLetter_t dst, CompStartRoute_t *plan)
{
	if (plan == 0)
	{
		return 0U;
	}
	switch (dst)
	{
		case CAM_LETTER_A:
			plan->tmain_turn_dir = -1;               /* Left onto Y_AB spine */
			plan->yfork_bias     = TRACK_BIAS_RIGHT; /* A is right branch of Y_AB */
			return 1U;
		case CAM_LETTER_B:
			plan->tmain_turn_dir = -1;               /* Left onto Y_AB spine */
			plan->yfork_bias     = TRACK_BIAS_LEFT;  /* B is left branch of Y_AB */
			return 1U;
		case CAM_LETTER_C:
			plan->tmain_turn_dir = +1;               /* Right onto Y_CD spine */
			plan->yfork_bias     = TRACK_BIAS_RIGHT; /* C is right branch of Y_CD */
			return 1U;
		case CAM_LETTER_D:
			plan->tmain_turn_dir = +1;               /* Right onto Y_CD spine */
			plan->yfork_bias     = TRACK_BIAS_LEFT;  /* D is left branch of Y_CD */
			return 1U;
		default:
			return 0U;
	}
}

/* =========================================================================
 * Helper Utilities
 * ========================================================================= */
static const char *Comp_TaskTag7(CompTask_t task)
{
	switch (task)
	{
		case COMP_TASK_1_E_PARK:        return "E-PARK ";
		case COMP_TASK_2_RECOGNIZE:     return "ID-ONLY";
		case COMP_TASK_3_GOTO_ABCD:     return "GOTO-AD";
		case COMP_TASK_4_ADV1_DELIVER:  return "ADV1-PK";
		case COMP_TASK_5_ADV2_TRANSFER: return "ADV2-2X";
		default:                        return "UNKNOWN";
	}
}

static const char *Comp_PhaseText16(MissionState_t st)
{
	switch (st)
	{
		case MST_SCAN_CARD1:        return "SCAN CARD 1...  ";
		case MST_SHOW_CARD1:        return "CARD 1 LOCKED!  ";
		case MST_START_PICK_ADV:    return "PICK1: ADVANCE  ";
		case MST_START_PICK_BRAKE:
		case MST_START_PICK_HOLD:   return "PICK1: MAG ON!  ";
		case MST_T1_TO_TMAIN:       return "T1: TRACK->TMAIN";
		case MST_T1_TMAIN_STOP:     return "T1: STOP @ TMAIN";
		case MST_T1_STRAIGHT_REAR4: return "T1: LAUNCH STR  ";
		case MST_T1_STRAIGHT_EXTRA: return "T1: ENTER E BOX ";
		case MST_LEG1_TO_TMAIN:     return "LEG1: S->TMAIN  ";
		case MST_LEG1_TMAIN_NUDGE:
		case MST_LEG1_TMAIN_TURN90:
		case MST_LEG1_TURN90_BRAKE: return "LEG1: TURN 90   ";
		case MST_SPINE_TO_YFORK:    return "NAV: SPINE->Y   ";
		case MST_YFORK_NUDGE:
		case MST_YFORK_TURN60:
		case MST_YFORK_BRAKE:       return "NAV: YFORK T60  ";
		case MST_BRANCH_TO_STOPBAR: return "NAV: BRANCH->BAR";
		case MST_T3_PARK_CROSS:
		case MST_T3_PARK_EXTRA:     return "T3: PARK IN BOX ";
		case MST_UNLOAD_ENTRY:      return "UNLOAD: ENTER   ";
		case MST_UNLOAD_BRAKE_DROP:
		case MST_UNLOAD_SETTLE:     return "UNLOAD: MAG OFF ";
		case MST_UNLOAD_BACKOFF:    return "UNLOAD: BACKOFF ";
		case MST_DONE:              return "*** COMPLETE ***";
		case MST_ERROR:             return "!! FAULT STOP !!";
		default:                    return "STANDBY         ";
	}
}

/* Differential-preserving anti-stiction breakaway launch pulse:
 * Boosts both wheels equally ONLY when max(|l|, |r|) < min_pwm during the first boost_ticks,
 * so static friction is cleanly overcome (fixes "car sits still until pushed"!) without
 * ever distorting PID differential steering torque!
 */
static void Comp_ApplyLaunchBoost(int16_t *l_pwm, int16_t *r_pwm, uint32_t ticks,
                                  int16_t min_pwm, uint32_t boost_ticks)
{
	int16_t al, ar, mx, delta;

	if (ticks >= boost_ticks)
	{
		return;
	}
	al = (*l_pwm < 0) ? (int16_t)(-(*l_pwm)) : (*l_pwm);
	ar = (*r_pwm < 0) ? (int16_t)(-(*r_pwm)) : (*r_pwm);
	mx = (al > ar) ? al : ar;
	if ((mx == 0) || (mx >= min_pwm))
	{
		return;
	}

	delta = (int16_t)(min_pwm - mx);
	if ((*l_pwm >= 0) && (*r_pwm >= 0))
	{
		*l_pwm = (int16_t)(*l_pwm + delta);
		*r_pwm = (int16_t)(*r_pwm + delta);
		if (*l_pwm > 95) *l_pwm = 95;
		if (*r_pwm > 95) *r_pwm = 95;
	}
	else if ((*l_pwm <= 0) && (*r_pwm <= 0))
	{
		*l_pwm = (int16_t)(*l_pwm - delta);
		*r_pwm = (int16_t)(*r_pwm - delta);
		if (*l_pwm < -95) *l_pwm = -95;
		if (*r_pwm < -95) *r_pwm = -95;
	}
}

/* Passive Rear 4-IR stop-bar scanner (with 100ms outer-sensor skew latch):
 * Returns 1 the instant Rear 4-IR scans the transverse stop-bar:
 *   - >= 3 rear sensors black simultaneously, OR
 *   - both outer sensors (X1 & X4, 0x09) black simultaneously, OR
 *   - both outer sensors latched within 100ms while >= 2 sensors active (skewed bar).
 */
static uint8_t Comp_CheckRearStopBar(uint8_t r_mask, uint8_t r_cnt)
{
	if ((r_cnt >= 3U) || ((r_mask & 0x09U) == 0x09U))
	{
		return 1U;
	}
	if (r_cnt >= 2U)
	{
		s_ctx.r_latch_mask |= r_mask;
		s_ctx.r_latch_age = 0;
		if ((s_ctx.r_latch_mask & 0x09U) == 0x09U)
		{
			return 1U;
		}
	}
	else if (s_ctx.r_latch_mask != 0U)
	{
		s_ctx.r_latch_age++;
		if (s_ctx.r_latch_age >= 10U)
		{
			s_ctx.r_latch_mask = 0;
		}
	}
	return 0U;
}

/* Adjust extra advance ticks independently for Task 1 (E-zone) vs Tasks 3/4 (A/B/C/D post-rear ~3cm) */
static void Comp_AdjustExtraTicks(int8_t dir)
{
	if (s_ctx.task == COMP_TASK_1_E_PARK)
	{
		if ((dir > 0) && (s_ctx.t1_extra_ticks < 240U))
		{
			s_ctx.t1_extra_ticks = (uint16_t)(s_ctx.t1_extra_ticks + 10U);
		}
		else if ((dir < 0) && (s_ctx.t1_extra_ticks > 20U))
		{
			s_ctx.t1_extra_ticks = (uint16_t)(s_ctx.t1_extra_ticks - 10U);
		}
		Serial_SendString("T1 E-Extra -> ");
		Serial_SendSignedInt((int32_t)s_ctx.t1_extra_ticks);
	}
	else if (s_ctx.task == COMP_TASK_5_ADV2_TRANSFER)
	{
		Serial_SendString("Task5 stop is fixed at Rear-4 line (extra=0)");
	}
	else
	{
		if ((dir > 0) && (s_ctx.zone_extra_ticks <= 90U))
		{
			s_ctx.zone_extra_ticks = (uint16_t)(s_ctx.zone_extra_ticks + 5U);
		}
		else if ((dir < 0) && (s_ctx.zone_extra_ticks >= 5U))
		{
			s_ctx.zone_extra_ticks = (uint16_t)(s_ctx.zone_extra_ticks - 5U);
		}
		Serial_SendString("Zone Extra -> ");
		Serial_SendSignedInt((int32_t)s_ctx.zone_extra_ticks);
	}
	Serial_SendString("\r\n");
	s_ctx.oled_dirty = 1U;
}

/* Transverse bar check: >=5 black OR >=4 spanning both left (X1~X3) and right (X6~X8) */
static uint8_t Comp_IsFrontTransverseBar(uint8_t mask, uint8_t cnt)
{
	if (cnt >= COMP_STOPBAR_MIN_CNT)
	{
		return 1U;
	}
	if ((cnt >= 4U) && ((mask & 0xE0U) != 0U) && ((mask & 0x07U) != 0U))
	{
		return 1U;
	}
	return 0U;
}

/* Bit span from leftmost active sensor to rightmost active sensor (0..8) */
static uint8_t Comp_BitSpan8(uint8_t mask)
{
	uint8_t lo = 8U;
	uint8_t hi = 0U;
	uint8_t i;

	if (mask == 0U)
	{
		return 0U;
	}
	for (i = 0; i < 8U; i++)
	{
		if ((mask >> (7U - i)) & 0x01U)
		{
			if (i < lo)
			{
				lo = i;
			}
			hi = i;
		}
	}
	return (uint8_t)(hi - lo + 1U);
}

/* True wide Y-fork signature: >=5 black bits OR split clusters with >=3 bits & span >=5
 * (Rejects narrow 2-bit flicker like 00101000 whose span is only 3!)
 */
static uint8_t Comp_IsWideYFork(uint8_t mask, uint8_t cnt)
{
	if (cnt >= 5U)
	{
		return 1U;
	}
	if (Track_HasSplitFork(mask) && (cnt >= 3U) && (Comp_BitSpan8(mask) >= 5U))
	{
		return 1U;
	}
	return 0U;
}

/* Gentle straight crawl with minor guide-line trim if a narrow 1..3 bit line is present */
static void Comp_DriveStraightGuided(int16_t base_l, int16_t base_r, uint8_t f_mask, uint8_t apply_soft)
{
	static const int8_t w[8] = { -7, -5, -3, -1, 1, 3, 5, 7 };
	uint8_t cnt = 0;
	int16_t sum = 0;
	int16_t trim = 0;
	int16_t l_pwm, r_pwm;
	uint8_t i;

	for (i = 0; i < 8; i++)
	{
		if ((f_mask >> (7U - i)) & 0x01U)
		{
			cnt++;
			sum += w[i];
		}
	}
	if (cnt >= 1U && cnt <= 3U)
	{
		trim = (int16_t)((sum * 3) / (int16_t)cnt);
		if (trim > 10)  trim = 10;
		if (trim < -10) trim = -10;
	}

	l_pwm = base_l + trim;
	r_pwm = base_r - trim;
	if (apply_soft)
	{
		Comp_ApplyLaunchBoost(&l_pwm, &r_pwm, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
	}
	robot_set_motor(l_pwm, r_pwm);
}

static void Comp_ResetStateCounters(void)
{
	s_ctx.state_ticks = 0;
	s_ctx.f_latch_mask = 0;
	s_ctx.f_latch_age = 0;
	s_ctx.r_latch_mask = 0;
	s_ctx.r_latch_age = 0;
	s_ctx.debounce_cnt = 0;
	s_ctx.sub_flag = 0;
	s_ctx.yfork_clear_cnt = 0;
	s_ctx.front_white_cnt = 0;
	s_ctx.front_line_cnt = 0;
}

static void Comp_EnterState(MissionState_t next_st, uint8_t log_and_oled)
{
	s_ctx.state = next_st;
	Comp_ResetStateCounters();
	if (log_and_oled)
	{
		s_ctx.oled_dirty = 1U;
		Serial_SendString("[STATE] ");
		Serial_SendString(Comp_PhaseText16(next_st));
		Serial_SendString(" T=");
		Serial_SendSignedInt((int32_t)(s_ctx.mission_ticks / 10U));
		Serial_SendString("0ms\r\n");
	}
}

/* Dynamic speed profile selector:
 *   0: S-curve cruise (fast straightaway, 3-tier curvature slowdown)
 *   1: Spine brisk departure after T_main 90-deg turn
 *   2: Spine precision slow approach entering Y_AB / Y_CD
 *   3: Branch approach to A/B/C/D stop-bar
 */
static void Comp_SetTrackingSpeed(uint8_t speed_mode)
{
	uint8_t carrying = Electromagnet_IsOn();

	switch (speed_mode)
	{
		case 1U: /* Spine brisk start */
			if (carrying) Track_SetSpeed(COMP_SPINE_CARRY_FAST_PWM, COMP_SPINE_CARRY_CORNER_PWM);
			else          Track_SetSpeed(COMP_SPINE_FAST_PWM, COMP_SPINE_FAST_CORNER_PWM);
			break;

		case 2U: /* Spine Y-fork precision approach */
			if (carrying) Track_SetSpeed(COMP_SPINE_CARRY_YFORK_PWM, COMP_SPINE_CARRY_YFORK_COR_PWM);
			else          Track_SetSpeed(COMP_SPINE_YFORK_PWM, COMP_SPINE_YFORK_CORNER_PWM);
			break;

		case 3U: /* Branch to stop-bar */
			if (carrying) Track_SetSpeed(COMP_BRANCH_CARRY_PWM, COMP_BRANCH_CARRY_CORNER_PWM);
			else          Track_SetSpeed(COMP_BRANCH_PWM, COMP_BRANCH_CORNER_PWM);
			break;

		default: /* 0: S-curve cruise */
			if (carrying) Track_SetSpeed(COMP_CARRY_PWM, COMP_CARRY_CORNER_PWM);
			else          Track_SetSpeed(COMP_CRUISE_PWM, COMP_CRUISE_CORNER_PWM);
			break;
	}
}

static void Comp_AbortToStandby(uint8_t is_estop)
{
	if (s_ctx.task == COMP_TASK_5_ADV2_TRANSFER)
	{
		Task5_Abort();
	}
	else
	{
		robot_set_motor(0, 0);
		Electromagnet_OFF();
		Camera_Cancel();
		Track_Reset();
		Track_SetBias(TRACK_BIAS_CENTER);
		Track_ResetSpeed();
		RearTrack4_SetBias(REAR4_BIAS_CENTER);
		RearTrack4_Reset();
		IrRemote_SetEnable(1U);
	}

	s_ctx.state = MST_STANDBY;
	Comp_ResetStateCounters();
	s_ctx.oled_dirty = 1U;

	if (is_estop)
	{
		SignalUI_Trigger(SIG_EVT_ERROR, 0);
		Serial_SendString(">>> EMERGENCY STOP -> STANDBY (Motors=0, Magnet=OFF) <<<\r\n");
	}
	else
	{
		SignalUI_Trigger(SIG_EVT_STANDBY, 0);
		Serial_SendString(">>> READY IN STANDBY <<<\r\n");
	}
}

static void Comp_FailWithError(const char *reason16)
{
	robot_set_motor(0, 0);
	Electromagnet_OFF();
	Camera_Cancel();
	IrRemote_SetEnable(1U);
	s_ctx.err_reason = reason16;
	s_ctx.state = MST_ERROR;
	Comp_ResetStateCounters();
	SignalUI_Trigger(SIG_EVT_ERROR, 0);
	SignalUI_OLED_DrawError((uint8_t)s_ctx.task, reason16);
	Serial_SendString("!!! MISSION ERROR: ");
	Serial_SendString(reason16);
	Serial_SendString(" !!!\r\n");
}

static void Comp_FinishSuccess(char zone_char)
{
	robot_set_motor(0, 0);
	Electromagnet_OFF();
	Camera_Cancel();
	IrRemote_SetEnable(1U);
	s_ctx.state = MST_DONE;
	Comp_ResetStateCounters();
	SignalUI_Trigger(SIG_EVT_ARRIVE_DONE, 0);
	SignalUI_OLED_DrawDone((uint8_t)s_ctx.task, zone_char, s_ctx.card1, s_ctx.card2, s_ctx.mission_ticks);

	Serial_SendString("*** MISSION T");
	Serial_SendByte((uint8_t)('0' + (uint8_t)s_ctx.task));
	Serial_SendString(" DONE! ZONE=");
	Serial_SendByte((uint8_t)zone_char);
	Serial_SendString(" C1=");
	Serial_SendByte((uint8_t)Camera_LetterToChar(s_ctx.card1));
	Serial_SendString(" C2=");
	Serial_SendByte((uint8_t)Camera_LetterToChar(s_ctx.card2));
	Serial_SendString(" TIME=");
	Serial_SendSignedInt((int32_t)(s_ctx.mission_ticks / 100U));
	Serial_SendString(".");
	Serial_SendByte((uint8_t)('0' + ((s_ctx.mission_ticks % 100U) / 10U)));
	Serial_SendString("s ***\r\n");
}

static void Comp_StartMission(void)
{
	if (s_ctx.task == COMP_TASK_5_ADV2_TRANSFER)
	{
		s_ctx.state = MST_TASK5_ACTIVE;
		Task5_Start();
		return;
	}

	robot_set_motor(0, 0);
	Electromagnet_OFF();
	Track_Reset();
	Track_SetBias(TRACK_BIAS_CENTER);
	Track_ResetSpeed();
	RearTrack4_SetBias(REAR4_BIAS_CENTER);
	RearTrack4_Reset();

	s_ctx.card1 = CAM_LETTER_NONE;
	s_ctx.card2 = CAM_LETTER_NONE;
	s_ctx.active_dest = CAM_LETTER_NONE;
	s_ctx.mission_ticks = 0;
	s_ctx.scan_retry_cnt = 0;

#if (COMP_IR_LOCK_ON_RUN == 1)
	/* Strict competition mode: disable IR reception once started to prevent stray IR interference */
	IrRemote_SetEnable(0U);
#endif

	SignalUI_Trigger(SIG_EVT_START, 0);
	Serial_SendString("\r\n>>> START TASK ");
	Serial_SendByte((uint8_t)('0' + (uint8_t)s_ctx.task));
	Serial_SendString(" [");
	Serial_SendString(Comp_TaskTag7(s_ctx.task));
	Serial_SendString("] <<<\r\n");

	if (s_ctx.task == COMP_TASK_1_E_PARK)
	{
		Comp_SetTrackingSpeed(0);
		Comp_EnterState(MST_T1_TO_TMAIN, 1U);
		SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
		                        s_ctx.card1, s_ctx.card2, 0U, 0U);
	}
	else
	{
		/* Tasks 2, 3, 4 all begin by recognizing Card 1 at Start S */
		Camera_RequestRecognize(1U, COMP_CAM_TIMEOUT_TICKS);
		SignalUI_Trigger(SIG_EVT_RECOGNIZING, 0);
		Comp_EnterState(MST_SCAN_CARD1, 1U);
		SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
		                        s_ctx.card1, s_ctx.card2, 0U, 0U);
	}
}

/* =========================================================================
 * Physical Button Initialization & Polling
 * ========================================================================= */
static void Comp_Buttons_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

#if (REAR_IR4_PIN_SCHEME == 0)
	/* PA15 is used by Rear4 X1; use optional external buttons on PB15 (Start) & PB14 (Mode) */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_14 | GPIO_Pin_15;
	GPIO_Init(GPIOB, &GPIO_InitStructure);
#else
	/* PA15 is FREE! Enable baseboard S1 button (JTAG already disabled by RearIr4_Init) */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_15;
	GPIO_Init(GPIOA, &GPIO_InitStructure);
#endif
}

static void Comp_SelectTask(CompTask_t new_task)
{
	if ((uint8_t)new_task < 1U || (uint8_t)new_task > 5U)
	{
		new_task = COMP_TASK_1_E_PARK;
	}
	s_ctx.task = new_task;
	SignalUI_Trigger(SIG_EVT_TASK_SELECT, (uint8_t)new_task);
	s_ctx.oled_dirty = 1U;
	Serial_SendString("Selected Task T");
	Serial_SendByte((uint8_t)('0' + (uint8_t)new_task));
	Serial_SendString(" [");
	Serial_SendString(Comp_TaskTag7(new_task));
	Serial_SendString("]\r\n");
}

static void Comp_PrintHelp(void)
{
	Serial_SendString("\r\n======================================================\r\n");
	Serial_SendString("  SECE B-Problem 5-Task Real-Map Competition Firmware\r\n");
	Serial_SendString("======================================================\r\n");
	Serial_SendString("Camera  : ");
	Serial_SendString(Camera_BackendName());
	Serial_SendString(" | OLED: " OLED_PIN_DESC_STR " | Rear4: " REAR_IR4_PIN_DESC_STR "\r\n");
	Task5_PrintMode();
	Serial_SendString("Tasks   : '1'=E-Park | '2'=Recog | '3'=Go ABCD | '4'=Adv1 Pick | '5'=Adv2 2-Leg\r\n");
	Serial_SendString("Control : 's'=Start/Stop | '0'/'x'=E-STOP | 'm'=Mute Buzzer | '?'=Help\r\n");
	Serial_SendString("MockCam : 'a'..'d'=Set Card1 (or inject while scanning) | 'A'..'D'=Set Card2\r\n");
	Serial_SendString("IR(PA8) : [1..5]=Task | [CH-/CH+]=Prev/Next | [PLAY]=Start/Stop | [0/NEXT]=E-STOP\r\n");
	Serial_SendString("          [6..9]=Mock C1(A..D)/Inject | [100+/200+]=Trim | [EQ]=Mute | [CH]=Mag\r\n");
	Serial_SendString("Current : T");
	Serial_SendByte((uint8_t)('0' + (uint8_t)s_ctx.task));
	Serial_SendString(" [");
	Serial_SendString(Comp_TaskTag7(s_ctx.task));
	Serial_SendString("] Mock C1=");
	Serial_SendByte((uint8_t)Camera_LetterToChar(Camera_MockGetCard1()));
	Serial_SendString(" C2=");
	Serial_SendByte((uint8_t)Camera_LetterToChar(Camera_MockGetCard2()));
	Serial_SendString("\r\n");
}

/* =========================================================================
 * 10ms Core Mission State Machine Step
 * ========================================================================= */
static void Comp_Step10ms(void)
{
	uint8_t f_mask = Irtracking8_ReadLineMask();
	uint8_t f_cnt  = Track_CountBits8(f_mask);
	uint8_t r_mask = RearIr4_ReadLineMask();
	uint8_t r_cnt  = RearIr4_CountBits(r_mask);

	if ((s_ctx.state != MST_STANDBY) && (s_ctx.state != MST_DONE) && (s_ctx.state != MST_ERROR))
	{
		s_ctx.mission_ticks++;
	}
	s_ctx.state_ticks++;

	switch (s_ctx.state)
	{
		case MST_STANDBY:
		case MST_DONE:
		case MST_ERROR:
			robot_set_motor(0, 0);
			break;

		/* =================================================================
		 * CARD 1 RECOGNITION & ANNOUNCEMENT (Tasks 2, 3, 4)
		 * ================================================================= */
		case MST_SCAN_CARD1:
		{
			CamState_t cs = Camera_GetState();
			robot_set_motor(0, 0);

			if (cs == CAM_ST_READY)
			{
				s_ctx.card1 = Camera_GetResult();
				s_ctx.active_dest = s_ctx.card1;
				SignalUI_TriggerLetter(s_ctx.card1);
				SignalUI_OLED_DrawLetterBanner(1U, s_ctx.card1, s_ctx.mission_ticks);

				Serial_SendString(">>> CARD 1 RECOGNIZED: ");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_ctx.card1));
				Serial_SendString(" (Conf=");
				Serial_SendSignedInt((int32_t)Camera_GetConfidence());
				Serial_SendString(")\r\n");

				Comp_EnterState(MST_SHOW_CARD1, 0U);
			}
			else if (cs == CAM_ST_TIMEOUT)
			{
				Comp_FailWithError("CAM1 TIMEOUT!   ");
			}
			break;
		}

		case MST_SHOW_CARD1:
		{
			robot_set_motor(0, 0);

			/* Wait until the 1..4 distinct letter beeps finish cleanly */
			if ((s_ctx.state_ticks >= COMP_LETTER_ANNOUNCE_MIN_TICKS) && (!SignalUI_IsPatternBusy()))
			{
				if (s_ctx.task == COMP_TASK_2_RECOGNIZE)
				{
					/* Task 2 complete right after issuing clear A/B/C/D signal! */
					IrRemote_SetEnable(1U);
					s_ctx.state = MST_DONE;
					Comp_ResetStateCounters();
					SignalUI_OLED_DrawDone((uint8_t)s_ctx.task,
					                       Camera_LetterToChar(s_ctx.card1),
					                       s_ctx.card1, CAM_LETTER_NONE, s_ctx.mission_ticks);
					Serial_SendString("*** TASK 2 DONE! LETTER=");
					Serial_SendByte((uint8_t)Camera_LetterToChar(s_ctx.card1));
					Serial_SendString(" ***\r\n");
					break;
				}

				if (!Comp_PlanFromStart(s_ctx.card1, &s_ctx.leg1_route))
				{
					Comp_FailWithError("BAD CARD1 ROUTE ");
					break;
				}

				Serial_SendString("[PLAN LEG1] S->");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_ctx.card1));
				Serial_SendString(" | T_main=");
				Serial_SendString((s_ctx.leg1_route.tmain_turn_dir < 0) ? "LEFT" : "RIGHT");
				Serial_SendString(" | Y_fork=");
				Serial_SendString((s_ctx.leg1_route.yfork_bias == TRACK_BIAS_LEFT) ? "LEFT\r\n" : "RIGHT\r\n");

				/* Does this task pick up an iron plate at Start S? */
				if (s_ctx.task == COMP_TASK_4_ADV1_DELIVER)
				{
					Comp_EnterState(MST_START_PICK_ADV, 1U);
					SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
					                        s_ctx.card1, s_ctx.card2, 0U, s_ctx.mission_ticks);
				}
				else
				{
					Track_Reset();
					Track_SetBias(TRACK_BIAS_CENTER);
					Comp_SetTrackingSpeed(0);
					Comp_EnterState(MST_LEG1_TO_TMAIN, 1U);
					SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
					                        s_ctx.card1, s_ctx.card2, 0U, s_ctx.mission_ticks);
				}
			}
			break;
		}

		/* =================================================================
		 * START S IRON PLATE PICKUP (Task 4)
		 * ================================================================= */
		case MST_START_PICK_ADV:
		{
			Comp_DriveStraightGuided(COMP_CRAWL_PWM_L, COMP_CRAWL_PWM_R, f_mask, 1U);
			if (s_ctx.state_ticks >= COMP_START_PICK_ADV_TICKS)
			{
				robot_set_motor(0, 0);
				Comp_EnterState(MST_START_PICK_BRAKE, 0U);
			}
			break;
		}

		case MST_START_PICK_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_ctx.state_ticks >= COMP_MAG_PRE_BRAKE_TICKS)
			{
				/* Staggered energization while stationary prevents 2x14500 brownout */
				Electromagnet_ON();
				SignalUI_Trigger(SIG_EVT_MAG_PICK, 0);
				Comp_EnterState(MST_START_PICK_HOLD, 1U);
				SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
				                        s_ctx.card1, s_ctx.card2, 1U, s_ctx.mission_ticks);
			}
			break;
		}

		case MST_START_PICK_HOLD:
		{
			robot_set_motor(0, 0);
			if (s_ctx.state_ticks >= COMP_MAG_HOLD_TICKS)
			{
				Track_Reset();
				Track_SetBias(TRACK_BIAS_CENTER);
				Comp_SetTrackingSpeed(0);
				Comp_EnterState(MST_LEG1_TO_TMAIN, 1U);
			}
			break;
		}

		/* =================================================================
		 * TASK 1: S -> T_main (Full Brake Stop 300ms) ->
		 *         Simultaneous Pure-Straight Launch (ZERO Rear-4 steering!) ->
		 *         Passive Rear-4 T_main Clear + Extra -> E Center!
		 * ================================================================= */
		case MST_T1_TO_TMAIN:
		{
			/* Start S bar clear guard: if front 8-IR starts sitting on the Start S bar,
			 * launch straight out cleanly with anti-stiction boost instead of stalling/snapping!
			 */
			if ((s_ctx.state_ticks <= COMP_START_BAR_CLEAR_TICKS) && (f_cnt >= 4U))
			{
				int16_t lp = 60, rp = 60;
				Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);
				break;
			}

			/* Only treat as T_main candidate when spanning BOTH left & right halves (never one-sided curve!) */
			{
				uint8_t tmain_cand = ((f_cnt >= 6U) || ((f_cnt >= 5U) && ((f_mask & 0xE0U) != 0U) && ((f_mask & 0x07U) != 0U))) ? 1U : 0U;

				if ((s_ctx.state_ticks >= COMP_T1_TMAIN_MIN_TICKS) && tmain_cand)
				{
					/* Lock straight immediately to prevent oblique 90-deg corner spin */
					robot_set_motor(52, 52);

					/* Rolling 100ms latch accumulates all 8 bits even if car hits spine tilted */
					s_ctx.f_latch_mask |= f_mask;
					s_ctx.f_latch_age = 0;

					if (s_ctx.f_latch_mask == 0xFFU)
					{
						robot_set_motor(0, 0);
						Comp_EnterState(MST_T1_TMAIN_STOP, 1U);
						break;
					}
					if (f_cnt >= COMP_T1_FRONT_ALL_REQ)
					{
						s_ctx.debounce_cnt++;
						if (s_ctx.debounce_cnt >= 3U)
						{
							robot_set_motor(0, 0);
							Comp_EnterState(MST_T1_TMAIN_STOP, 1U);
							break;
						}
					}
				}
				else
				{
					TrackStatus_t st;
					int16_t lp, rp;
					if (s_ctx.f_latch_mask != 0U)
					{
						s_ctx.f_latch_age++;
						if ((f_cnt <= 2U) || (s_ctx.f_latch_age >= 10U))
						{
							s_ctx.f_latch_mask = 0;
							s_ctx.debounce_cnt = 0;
						}
					}
					Track_UpdateWithMask(f_mask);
					st = Track_GetStatus();
					if (st.auto_stopped)
					{
						Comp_FailWithError("T1 LOST S-CURVE!");
						break;
					}
					lp = st.left_pwm;
					rp = st.right_pwm;
					Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
					robot_set_motor(lp, rp);
				}
			}
			break;
		}

		case MST_T1_TMAIN_STOP:
		{
			/* Full 300ms dead stop on T_main to dissipate all S-curve momentum & yaw inertia */
			robot_set_motor(0, 0);
			if (s_ctx.state_ticks >= COMP_T1_STOP_PAUSE_TICKS)
			{
				Comp_EnterState(MST_T1_STRAIGHT_REAR4, 1U);
			}
			break;
		}

		case MST_T1_STRAIGHT_REAR4:
		{
			/* Simultaneous pure-straight launch from dead stop (ZERO Rear-4 steering or squaring!):
			 *   First 100ms: symmetric anti-stiction launch pulse (64, 64) so both wheels start together.
			 *   Thereafter : pure straight (COMP_STRAIGHT_PWM_L, COMP_STRAIGHT_PWM_R).
			 *   Rear 4-IR is ONLY used passively to mark when rear clears T_main (with 1.5s cap)!
			 */
			int16_t lp = COMP_STRAIGHT_PWM_L;
			int16_t rp = COMP_STRAIGHT_PWM_R;
			uint8_t bl = (uint8_t)((r_mask >> 3) & 0x01U);
			uint8_t br = (uint8_t)(r_mask & 0x01U);

			Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
			robot_set_motor(lp, rp);

			if (!s_ctx.sub_flag)
			{
				if ((s_ctx.state_ticks >= COMP_T1_REAR_MIN_TICKS) &&
				    ((r_cnt >= 3U) || (bl && br)))
				{
					s_ctx.sub_flag = 1U;
					s_ctx.debounce_cnt = 0;
				}
			}
			else
			{
				if (r_cnt == 0U)
				{
					if (++s_ctx.debounce_cnt >= 2U)
					{
						Comp_EnterState(MST_T1_STRAIGHT_EXTRA, 1U);
						break;
					}
				}
				else
				{
					s_ctx.debounce_cnt = 0;
				}
			}

			if (s_ctx.state_ticks >= COMP_T1_REAR_TIMEOUT_TICKS)
			{
				Comp_EnterState(MST_T1_STRAIGHT_EXTRA, 1U);
			}
			break;
		}

		case MST_T1_STRAIGHT_EXTRA:
		{
			/* Pure straight advance ~22-24cm (120 ticks @ PWM=56, live tunable VOL+/VOL-) into E center! */
			robot_set_motor(COMP_STRAIGHT_PWM_L, COMP_STRAIGHT_PWM_R);
			if (s_ctx.state_ticks >= (uint32_t)s_ctx.t1_extra_ticks)
			{
				Comp_FinishSuccess('E');
			}
			break;
		}

		/* =================================================================
		 * LEG 1: Start S -> T_main -> 90-deg Turn onto Spine
		 * ================================================================= */
		case MST_LEG1_TO_TMAIN:
		{
			/* Start S bar clear guard: when car starts with Front 8-IR sitting ON Start S bar,
			 * drive straight out cleanly with anti-stiction launch boost (never stalls waiting for push!).
			 */
			if ((s_ctx.state_ticks <= COMP_START_BAR_CLEAR_TICKS) && (f_cnt >= 4U))
			{
				int16_t lp = 58, rp = 58;
				Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);
				break;
			}

			/* Strict T_main guard: NEVER lock straight or false-trigger on an S-curve! */
			{
				uint8_t tmain_cand = ((f_cnt >= 6U) || ((f_cnt >= 5U) && ((f_mask & 0xE0U) != 0U) && ((f_mask & 0x07U) != 0U))) ? 1U : 0U;

				if ((s_ctx.state_ticks >= COMP_TMAIN_MIN_TICKS) && tmain_cand)
				{
					robot_set_motor(50, 50);
					s_ctx.f_latch_mask |= f_mask;
					s_ctx.f_latch_age = 0;

					if (s_ctx.f_latch_mask == 0xFFU)
					{
						Comp_EnterState(MST_LEG1_TMAIN_NUDGE, 1U);
						break;
					}
					if (f_cnt >= COMP_TMAIN_FRONT_ALL_REQ)
					{
						s_ctx.debounce_cnt++;
						if (s_ctx.debounce_cnt >= 3U)
						{
							Comp_EnterState(MST_LEG1_TMAIN_NUDGE, 1U);
							break;
						}
					}
				}
				else
				{
					TrackStatus_t st;
					int16_t lp, rp;
					if (s_ctx.f_latch_mask != 0U)
					{
						s_ctx.f_latch_age++;
						if ((f_cnt <= 2U) || (s_ctx.f_latch_age >= 10U))
						{
							s_ctx.f_latch_mask = 0;
							s_ctx.debounce_cnt = 0;
						}
					}
					Track_UpdateWithMask(f_mask);
					st = Track_GetStatus();
					if (st.auto_stopped)
					{
						Comp_FailWithError("LOST ON S-CURVE!");
						break;
					}
					lp = st.left_pwm;
					rp = st.right_pwm;
					Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
					robot_set_motor(lp, rp);
				}
			}
			break;
		}

		case MST_LEG1_TMAIN_NUDGE:
		{
			/* Pure-straight nudge (balanced by global motor trim) so axle lands cleanly on T_main! */
			robot_set_motor(COMP_STRAIGHT_PWM_L, COMP_STRAIGHT_PWM_R);

			/* Self-healing T_main verification: ahead of REAL T_main is pure-white E entrance!
			 * If Front 8-IR NEVER sees white and stays on a centered narrow black line, it was
			 * a false trigger (floor crease/shadow) -> abort turn & resume S-curve tracking!
			 */
			if (s_ctx.state_ticks >= 18U)
			{
				if (f_cnt == 0U)
				{
					if (s_ctx.front_white_cnt < 250U) s_ctx.front_white_cnt++;
				}
				else if (((f_mask & 0x3CU) != 0U) && (f_cnt <= 3U))
				{
					if (s_ctx.front_line_cnt < 250U) s_ctx.front_line_cnt++;
				}
			}

			if (s_ctx.state_ticks >= COMP_TMAIN_NUDGE_TICKS)
			{
				if ((s_ctx.front_white_cnt == 0U) && (s_ctx.front_line_cnt >= 15U))
				{
					Track_Reset();
					Track_SetBias(TRACK_BIAS_CENTER);
					Comp_SetTrackingSpeed(0U);
					Comp_EnterState(MST_LEG1_TO_TMAIN, 1U);
					s_ctx.state_ticks = (COMP_TMAIN_MIN_TICKS > 80U) ? (COMP_TMAIN_MIN_TICKS - 80U) : 0U;
					break;
				}
				robot_set_motor(0, 0);
				Comp_EnterState(MST_LEG1_TMAIN_TURN90, 1U);
			}
			break;
		}

		case MST_LEG1_TMAIN_TURN90:
		{
			/* Closed-loop 2-phase 90-deg turn (4WD skid-steer stall-proof & true-center X4/X5 lock!):
			 *   Phase 0 (sub_flag==0): Spin at 68 PWM until >=MIN_TICKS AND Front 8-IR sees pure white 30ms.
			 *   Phase 1 (sub_flag==1): Search at 60 PWM (auto-boosts to 68 PWM after 0.9s if low battery!)
			 *                          until true center X4/X5 (0x18) locks squarely onto the spine!
			 */
			int8_t  dir = s_ctx.leg1_route.tmain_turn_dir; /* -1=LEFT, +1=RIGHT */
			int16_t pwm = ((!s_ctx.sub_flag) || (s_ctx.state_ticks >= COMP_TURN90_BOOST_TICKS))
			              ? COMP_TURN90_SPIN_PWM : COMP_TURN90_SEARCH_PWM;
			uint8_t cap_mask = (s_ctx.state_ticks >= COMP_TURN90_BOOST_TICKS) ? 0x3CU : 0x18U;

			robot_set_motor((dir > 0) ? pwm : (-pwm), (dir > 0) ? (-pwm) : pwm);

			if (!s_ctx.sub_flag)
			{
				if (s_ctx.state_ticks >= COMP_TURN90_MIN_TICKS)
				{
					if (f_cnt == 0U)
					{
						s_ctx.debounce_cnt++;
						if (s_ctx.debounce_cnt >= 3U)
						{
							s_ctx.sub_flag = 1U;
							s_ctx.debounce_cnt = 0;
						}
					}
					else
					{
						s_ctx.debounce_cnt = 0;
					}
				}
			}
			else
			{
				if (((f_mask & cap_mask) != 0U) && (f_cnt <= 4U))
				{
					robot_set_motor(0, 0);
					Comp_EnterState(MST_LEG1_TURN90_BRAKE, 0U);
					break;
				}
			}

			if (s_ctx.state_ticks >= COMP_TURN90_MAX_TICKS)
			{
				robot_set_motor(0, 0);
				Comp_EnterState(MST_LEG1_TURN90_BRAKE, 0U);
			}
			break;
		}

		case MST_LEG1_TURN90_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_ctx.state_ticks >= COMP_BRAKE_SETTLE_TICKS)
			{
				Track_Reset();
				Track_SetBias(TRACK_BIAS_CENTER);
				Comp_SetTrackingSpeed(1U); /* Spine speed */
				s_ctx.spine_total_ticks = 0;
				Comp_EnterState(MST_SPINE_TO_YFORK, 1U);
			}
			break;
		}

		/* =================================================================
		 * SHARED NAVIGATION: Spine (Dynamic Slowdown) -> Y-Fork Verify + 60-deg Turn -> Branch
		 * ================================================================= */
		case MST_SPINE_TO_YFORK:
		{
			if (s_ctx.spine_total_ticks < 60000U)
			{
				s_ctx.spine_total_ticks++;
			}

			/* Dynamic speed: brisk exit from T_main, then automatically drop to precision
			 * Y-fork approach speed after 0.35s so Y_AB/Y_CD is NEVER missed even on fast batteries!
			 */
			if (s_ctx.spine_total_ticks == COMP_SPINE_SLOWDOWN_TICKS)
			{
				Comp_SetTrackingSpeed(2U);
			}

			/* Arm wide Y-fork detection at 0.45s (front 8-IR is ~14-18cm along the 30.4cm spine run).
			 * False spine glitches are safely rejected in MST_YFORK_NUDGE within 40ms!
			 */
			if (s_ctx.spine_total_ticks >= COMP_SPINE_YFORK_MIN_TICKS)
			{
				if (Comp_IsWideYFork(f_mask, f_cnt))
				{
					robot_set_motor(COMP_CRAWL_PWM_L, COMP_CRAWL_PWM_R);
					s_ctx.debounce_cnt++;
					s_ctx.yfork_clear_cnt = 0;
					if (s_ctx.debounce_cnt >= 2U)
					{
						Comp_EnterState(MST_YFORK_NUDGE, 1U);
						break;
					}
					break;
				}
				else if (f_cnt == 0U)
				{
					s_ctx.debounce_cnt = 0;
					s_ctx.yfork_clear_cnt++;
					if (s_ctx.yfork_clear_cnt >= COMP_YFORK_ALLWHITE_FALLBACK)
					{
						Comp_EnterState(MST_YFORK_NUDGE, 1U);
						s_ctx.sub_flag = 1U;
						s_ctx.state_ticks = COMP_YFORK_ALLWHITE_FALLBACK;
						break;
					}
				}
				else
				{
					s_ctx.debounce_cnt = 0;
					s_ctx.yfork_clear_cnt = 0;
				}
			}

			{
				TrackStatus_t st;
				int16_t lp, rp;
				Track_UpdateWithMask(f_mask);
				st = Track_GetStatus();
				if (st.auto_stopped)
				{
					Comp_FailWithError("LOST ON SPINE!  ");
					break;
				}
				lp = st.left_pwm;
				rp = st.right_pwm;
				Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.spine_total_ticks, 60, COMP_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);
			}

			if (s_ctx.spine_total_ticks >= COMP_SPINE_YFORK_MAX_TICKS)
			{
				Comp_EnterState(MST_YFORK_TURN60, 1U);
			}
			break;
		}

		case MST_YFORK_NUDGE:
		{
			/* Two-phase disturbance-proof Y-fork confirmation & axle alignment:
			 *   sub_flag == 0 (VERIFY): Real Y-fork MUST exit into pure all-white (f_cnt==0 for 30ms)!
			 *                           Only a STRICTLY centered narrow line (X4/X5, no outer wing!)
			 *                           aborts back to SPINE (never locks onto shallower B/D branch!).
			 *   sub_flag == 1 (COMMIT): Confirmed real Y-fork! Crawl extra ~6cm -> MST_YFORK_TURN60!
			 */
			if (!s_ctx.sub_flag)
			{
				if (s_ctx.spine_total_ticks < 60000U)
				{
					s_ctx.spine_total_ticks++;
				}

				if (f_cnt == 0U)
				{
					robot_set_motor(COMP_PARK_CRAWL_PWM_L, COMP_PARK_CRAWL_PWM_R);
					s_ctx.debounce_cnt++;
					s_ctx.front_line_cnt = 0;
					if (s_ctx.debounce_cnt >= 3U)
					{
						s_ctx.sub_flag = 1U;
						s_ctx.state_ticks = 0;
						s_ctx.debounce_cnt = 0;
						s_ctx.front_line_cnt = 0;
					}
				}
				else if ((f_cnt >= 1U) && (f_cnt <= 3U) && ((f_mask & 0x18U) != 0U) &&
				         ((f_mask & 0x81U) == 0U) && (!Track_HasSplitFork(f_mask)))
				{
					/* Strictly centered X4/X5 straight spine -> keep PID tracking & abort in 40ms */
					Track_UpdateWithMask(f_mask);
					s_ctx.debounce_cnt = 0;
					s_ctx.front_line_cnt++;
					if (s_ctx.front_line_cnt >= 4U)
					{
						Serial_SendString("[Y-VERIFY] Spine glitch aborted -> resume SPINE\r\n");
						Comp_EnterState(MST_SPINE_TO_YFORK, 0U);
						break;
					}
				}
				else
				{
					robot_set_motor(COMP_PARK_CRAWL_PWM_L, COMP_PARK_CRAWL_PWM_R);
					s_ctx.debounce_cnt = 0;
					s_ctx.front_line_cnt = 0;
				}

				if (s_ctx.state_ticks >= COMP_YFORK_VERIFY_CAP_TICKS)
				{
					Serial_SendString("[Y-VERIFY] No white exit -> resume SPINE\r\n");
					Comp_EnterState(MST_SPINE_TO_YFORK, 0U);
				}
			}
			else
			{
				robot_set_motor(COMP_PARK_CRAWL_PWM_L, COMP_PARK_CRAWL_PWM_R);
				if (s_ctx.state_ticks >= COMP_YFORK_EXTRA_WHITE_TICKS)
				{
					robot_set_motor(0, 0);
					Serial_SendString("[Y-TURN] DEST=");
					Serial_SendByte((uint8_t)Camera_LetterToChar(s_ctx.active_dest));
					Serial_SendString((s_ctx.active_dest == CAM_LETTER_B || s_ctx.active_dest == CAM_LETTER_D)
					                  ? " DIR=LEFT(-1)\r\n" : " DIR=RIGHT(+1)\r\n");
					Comp_EnterState(MST_YFORK_TURN60, 1U);
				}
			}
			break;
		}

		case MST_YFORK_TURN60:
		{
			/* Closed-loop 60-deg spin into chosen branch (B/D = LEFT -1, A/C = RIGHT +1).
			 * Uses 66->58 PWM (above 4WD skid-steer stiction, auto-boosts at 0.8s!) and true-center X4/X5 lock!
			 */
			int8_t  dir = (s_ctx.active_dest == CAM_LETTER_B || s_ctx.active_dest == CAM_LETTER_D) ? (-1) : (+1);
			int16_t pwm = ((s_ctx.state_ticks < COMP_TURN60_SLOW_TICKS) || (s_ctx.state_ticks >= COMP_TURN60_BOOST_TICKS))
			              ? COMP_TURN60_SPIN_PWM : COMP_TURN60_SEARCH_PWM;
			uint8_t cap_mask = (s_ctx.state_ticks >= COMP_TURN60_BOOST_TICKS) ? 0x3CU : 0x18U;

			robot_set_motor((dir > 0) ? pwm : (-pwm), (dir > 0) ? (-pwm) : pwm);

			if ((s_ctx.state_ticks >= COMP_TURN60_MIN_TICKS) &&
			    ((f_mask & cap_mask) != 0U) && (f_cnt <= 4U))
			{
				robot_set_motor(0, 0);
				Comp_EnterState(MST_YFORK_BRAKE, 0U);
				break;
			}

			if (s_ctx.state_ticks >= COMP_TURN60_MAX_TICKS)
			{
				robot_set_motor(0, 0);
				Comp_EnterState(MST_YFORK_BRAKE, 0U);
			}
			break;
		}

		case MST_YFORK_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_ctx.state_ticks >= COMP_BRAKE_SETTLE_TICKS)
			{
				Track_Reset();
				Track_SetBias(TRACK_BIAS_CENTER);
				Comp_SetTrackingSpeed(3U); /* Controlled branch approach speed */
				Comp_EnterState(MST_BRANCH_TO_STOPBAR, 1U);
			}
			break;
		}

		case MST_BRANCH_TO_STOPBAR:
		{
			uint8_t bar_cand = Comp_IsFrontTransverseBar(f_mask, f_cnt);

			if ((s_ctx.state_ticks >= COMP_BRANCH_STOPBAR_BLANK_TICKS) && bar_cand)
			{
				uint8_t lat_span;
				robot_set_motor(COMP_CRAWL_PWM_L, COMP_CRAWL_PWM_R);
				s_ctx.f_latch_mask |= f_mask;
				s_ctx.f_latch_age = 0;
				lat_span = (((s_ctx.f_latch_mask & 0xE0U) != 0U) && ((s_ctx.f_latch_mask & 0x07U) != 0U)) ? 1U : 0U;

				if ((s_ctx.f_latch_mask == 0xFFU) || (lat_span && (Track_CountBits8(s_ctx.f_latch_mask) >= 6U)))
				{
					s_ctx.debounce_cnt++;
					if (((s_ctx.f_latch_mask == 0xFFU) && (s_ctx.debounce_cnt >= 2U)) || (s_ctx.debounce_cnt >= 3U))
					{
						if (s_ctx.task == COMP_TASK_3_GOTO_ABCD)
						{
							robot_set_motor(0, 0);
							Comp_EnterState(MST_T3_PARK_CROSS, 1U);
						}
						else
						{
							robot_set_motor(0, 0);
							Comp_EnterState(MST_UNLOAD_ENTRY, 1U);
						}
						break;
					}
				}
			}
			else
			{
				TrackStatus_t st;
				int16_t lp, rp;
				if (s_ctx.f_latch_mask != 0U)
				{
					s_ctx.f_latch_age++;
					if ((f_cnt <= 2U) || (s_ctx.f_latch_age >= 10U))
					{
						s_ctx.f_latch_mask = 0;
						s_ctx.debounce_cnt = 0;
					}
				}
				Track_UpdateWithMask(f_mask);
				st = Track_GetStatus();
				if (st.auto_stopped)
				{
					Comp_FailWithError("LOST ON BRANCH! ");
					break;
				}
				lp = st.left_pwm;
				rp = st.right_pwm;
				Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, 58, 8U);
				robot_set_motor(lp, rp);
			}
			break;
		}

		/* =================================================================
		 * TASK 3 PARKING: Full Stop 300ms -> Pure-Straight Launch (like T1!) ->
		 *                 Passive Rear-4 Scans Stop-Bar -> Extra ~3cm (live VOL+/VOL-!)
		 * ================================================================= */
		case MST_T3_PARK_CROSS:
		{
			if (s_ctx.sub_flag == 0U)
			{
				/* Full 300ms dead stop on stop-bar to kill branch inertia (identical to Task 1!) */
				robot_set_motor(0, 0);
				if (s_ctx.state_ticks >= COMP_T1_STOP_PAUSE_TICKS)
				{
					s_ctx.sub_flag = 1U;
					s_ctx.state_ticks = 0;
					s_ctx.r_latch_mask = 0;
					s_ctx.r_latch_age = 0;
				}
			}
			else
			{
				/* Simultaneous pure-straight launch (globally balanced by motor trim, ZERO Rear-4 steering!) */
				int16_t lp = COMP_STRAIGHT_PWM_L;
				int16_t rp = COMP_STRAIGHT_PWM_R;

				Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);

				if ((s_ctx.state_ticks >= COMP_UNLOAD_REAR_MIN_TICKS) && Comp_CheckRearStopBar(r_mask, r_cnt))
				{
					Comp_EnterState(MST_T3_PARK_EXTRA, 1U);
					break;
				}
				if (s_ctx.state_ticks >= COMP_T3_PARK_TIMEOUT_TICKS)
				{
					Comp_FinishSuccess(Camera_LetterToChar(s_ctx.active_dest));
				}
			}
			break;
		}

		case MST_T3_PARK_EXTRA:
		{
			/* Independent A/B/C/D post-rear extra advance (~3cm default = 20 ticks, live tunable VOL+/VOL-) */
			if (s_ctx.zone_extra_ticks == 0U)
			{
				Comp_FinishSuccess(Camera_LetterToChar(s_ctx.active_dest));
				break;
			}
			robot_set_motor(COMP_STRAIGHT_PWM_L, COMP_STRAIGHT_PWM_R);
			if (s_ctx.state_ticks >= (uint32_t)s_ctx.zone_extra_ticks)
			{
				Comp_FinishSuccess(Camera_LetterToChar(s_ctx.active_dest));
			}
			break;
		}

		/* =================================================================
		 * FINAL UNLOAD (Task 4): Full Stop 300ms -> Pure-Straight Launch (like T1!) ->
		 *                                       Passive Rear-4 Scans Stop-Bar -> Extra ~3cm -> Drop!
		 * ================================================================= */
		case MST_UNLOAD_ENTRY:
		{
			if (s_ctx.sub_flag == 0U)
			{
				/* Full 300ms dead stop on stop-bar to kill branch inertia (identical to Task 1 & Task 3!) */
				robot_set_motor(0, 0);
				if (s_ctx.state_ticks >= COMP_T1_STOP_PAUSE_TICKS)
				{
					s_ctx.sub_flag = 1U;
					s_ctx.state_ticks = 0;
					s_ctx.r_latch_mask = 0;
					s_ctx.r_latch_age = 0;
					s_ctx.front_white_cnt = 0;
					s_ctx.front_line_cnt = 0;
				}
			}
			else if (s_ctx.sub_flag == 1U)
			{
				int16_t lp = COMP_STRAIGHT_PWM_L;
				int16_t rp = COMP_STRAIGHT_PWM_R;

				/* Self-healing guard: past a REAL A/B/C/D stop-bar, the box floor is PURE WHITE! */
				if (f_cnt == 0U)
				{
					if (s_ctx.front_white_cnt < 250U) s_ctx.front_white_cnt++;
					s_ctx.front_line_cnt = 0;
				}
				else if ((s_ctx.state_ticks >= 30U) && (s_ctx.front_white_cnt == 0U) && (f_cnt <= 3U))
				{
					s_ctx.front_line_cnt++;
					if (s_ctx.front_line_cnt >= 20U)
					{
						Track_Reset();
						Track_SetBias(TRACK_BIAS_CENTER);
						Comp_SetTrackingSpeed(3U);
						Comp_EnterState(MST_BRANCH_TO_STOPBAR, 1U);
						s_ctx.state_ticks = COMP_BRANCH_STOPBAR_BLANK_TICKS;
						break;
					}
				}

				/* Simultaneous pure-straight launch (globally balanced by motor trim, ZERO Rear-4 steering!) */
				Comp_ApplyLaunchBoost(&lp, &rp, s_ctx.state_ticks, COMP_LAUNCH_MIN_PWM, COMP_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);

				if ((s_ctx.state_ticks >= COMP_UNLOAD_REAR_MIN_TICKS) && Comp_CheckRearStopBar(r_mask, r_cnt))
				{
					if (s_ctx.zone_extra_ticks == 0U)
					{
						robot_set_motor(0, 0);
						Comp_EnterState(MST_UNLOAD_BRAKE_DROP, 1U);
					}
					else
					{
						s_ctx.sub_flag = 2U;
						s_ctx.state_ticks = 0;
					}
					break;
				}

				if (s_ctx.state_ticks >= COMP_UNLOAD_TIMEOUT_TICKS)
				{
					robot_set_motor(0, 0);
					Comp_EnterState(MST_UNLOAD_BRAKE_DROP, 1U);
				}
			}
			else
			{
				/* Independent A/B/C/D post-rear extra advance (~3cm default = 20 ticks, live tunable VOL+/VOL-) */
				robot_set_motor(COMP_STRAIGHT_PWM_L, COMP_STRAIGHT_PWM_R);
				if (s_ctx.state_ticks >= (uint32_t)s_ctx.zone_extra_ticks)
				{
					robot_set_motor(0, 0);
					Comp_EnterState(MST_UNLOAD_BRAKE_DROP, 1U);
				}
			}
			break;
		}

		case MST_UNLOAD_BRAKE_DROP:
		{
			robot_set_motor(0, 0);
			/* Wait 200ms dead-still before cutting magnet so iron plate drops straight without sliding */
			if (s_ctx.state_ticks >= COMP_BRAKE_SETTLE_TICKS)
			{
				Electromagnet_OFF();
				SignalUI_Trigger(SIG_EVT_MAG_DROP, 0);
				Comp_EnterState(MST_UNLOAD_SETTLE, 1U);
				SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
				                        s_ctx.card1, s_ctx.card2, 0U, s_ctx.mission_ticks);
			}
			break;
		}

		case MST_UNLOAD_SETTLE:
		{
			robot_set_motor(0, 0);
			if (s_ctx.state_ticks >= COMP_DROP_SETTLE_TICKS)
			{
				if (COMP_ADV1_DROP_BACKOFF_TICKS > 0U)
				{
					Comp_EnterState(MST_UNLOAD_BACKOFF, 1U);
				}
				else
				{
					Comp_FinishSuccess(Camera_LetterToChar(s_ctx.active_dest));
				}
			}
			break;
		}

		case MST_UNLOAD_BACKOFF:
		{
#if (COMP_ADV1_DROP_BACKOFF_TICKS > 0U)
			robot_set_motor(-COMP_CRAWL_PWM_L, -COMP_CRAWL_PWM_R);
			if (s_ctx.state_ticks >= COMP_ADV1_DROP_BACKOFF_TICKS)
			{
				Comp_FinishSuccess(Camera_LetterToChar(s_ctx.active_dest));
			}
#else
			Comp_FinishSuccess(Camera_LetterToChar(s_ctx.active_dest));
#endif
			break;
		}

		default:
			Comp_AbortToStandby(1U);
			break;
	}
}

static void Comp_Serial_PrintHex8(uint8_t val)
{
	static const char hex[] = "0123456789ABCDEF";
	Serial_SendByte((uint8_t)hex[(val >> 4) & 0x0FU]);
	Serial_SendByte((uint8_t)hex[val & 0x0FU]);
}

static CamLetter_t Comp_CycleLetter(CamLetter_t cur, int8_t delta)
{
	int8_t idx = (int8_t)cur;
	if (idx < 1 || idx > 4) idx = 1;
	idx = (int8_t)(idx + delta);
	if (idx > 4) idx = 1;
	if (idx < 1) idx = 4;
	return (CamLetter_t)idx;
}

static void Comp_HandleIrKey(uint8_t cmd, uint8_t *auto_arm, uint16_t *auto_rem)
{
	uint8_t is_idle = (s_ctx.state == MST_STANDBY || s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR) ? 1U : 0U;

	Serial_SendString("[IR] CMD=0x");
	Comp_Serial_PrintHex8(cmd);
	Serial_SendString(" [");
	Serial_SendString(IrRemote_KeyName(cmd));
	Serial_SendString("]\r\n");

	/* Always-active Emergency Stop keys: [0] or [NEXT] */
	if ((cmd == IR_KEY_0) || (cmd == IR_KEY_NEXT))
	{
		*auto_arm = 0U;
		*auto_rem = 0U;
		Comp_AbortToStandby(is_idle ? 0U : 1U);
		return;
	}

	/* [PLAY/PAUSE]: Start from standby, Reset from DONE/ERROR, or E-Stop while running */
	if (cmd == IR_KEY_PLAY)
	{
		*auto_arm = 0U;
		*auto_rem = 0U;
		if (s_ctx.state == MST_STANDBY)
		{
			Comp_StartMission();
		}
		else if (s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR)
		{
			Comp_AbortToStandby(0U);
		}
		else
		{
			Comp_AbortToStandby(1U);
		}
		return;
	}

	/* [EQ]: Mute / Unmute buzzer anytime */
	if (cmd == IR_KEY_EQ)
	{
		SignalUI_SetBuzzerEnable(SignalUI_GetBuzzerEnable() ? 0U : 1U);
		s_ctx.oled_dirty = 1U;
		Serial_SendString(SignalUI_GetBuzzerEnable() ? "Buzzer: ON\r\n" : "Buzzer: MUTED\r\n");
		return;
	}

	/* [6 / 7 / 8 / 9]: Set Mock Card1 (A/B/C/D) in standby OR live-inject while scanning */
	if ((cmd == IR_KEY_6) || (cmd == IR_KEY_7) || (cmd == IR_KEY_8) || (cmd == IR_KEY_9))
	{
		CamLetter_t l = (cmd == IR_KEY_6) ? CAM_LETTER_A :
		                (cmd == IR_KEY_7) ? CAM_LETTER_B :
		                (cmd == IR_KEY_8) ? CAM_LETTER_C : CAM_LETTER_D;
		if (Camera_GetState() == CAM_ST_BUSY)
		{
			Camera_InjectLetter(l);
			Serial_SendString("[IR CAM INJECT] ");
			Serial_SendByte((uint8_t)Camera_LetterToChar(l));
			Serial_SendString("\r\n");
		}
		else if (is_idle)
		{
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Camera_MockSetCards(l, Camera_MockGetCard2());
			SignalUI_TriggerLetter(l);
			s_ctx.oled_dirty = 1U;
			Serial_SendString("IR Mock Card1 -> ");
			Serial_SendByte((uint8_t)Camera_LetterToChar(l));
			Serial_SendString("\r\n");
		}
		return;
	}

	/* Remaining mode-switching & bench-test keys ONLY apply when stopped/idle */
	if (!is_idle)
	{
		return;
	}

	switch (cmd)
	{
		case IR_KEY_1:
		case IR_KEY_2:
		case IR_KEY_3:
		case IR_KEY_4:
		case IR_KEY_5:
		{
			CompTask_t t = (cmd == IR_KEY_1) ? COMP_TASK_1_E_PARK :
			               (cmd == IR_KEY_2) ? COMP_TASK_2_RECOGNIZE :
			               (cmd == IR_KEY_3) ? COMP_TASK_3_GOTO_ABCD :
			               (cmd == IR_KEY_4) ? COMP_TASK_4_ADV1_DELIVER :
			                                   COMP_TASK_5_ADV2_TRANSFER;
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Comp_SelectTask(t);
			break;
		}

		case IR_KEY_CH_MINUS:
		{
			uint8_t prev = ((uint8_t)s_ctx.task <= 1U) ? 5U : (uint8_t)((uint8_t)s_ctx.task - 1U);
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Comp_SelectTask((CompTask_t)prev);
			break;
		}

		case IR_KEY_CH_PLUS:
		{
			uint8_t nxt = ((uint8_t)s_ctx.task >= 5U) ? 1U : (uint8_t)((uint8_t)s_ctx.task + 1U);
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Comp_SelectTask((CompTask_t)nxt);
			break;
		}

		case IR_KEY_PREV:
		{
			CamLetter_t nc1 = Comp_CycleLetter(Camera_MockGetCard1(), +1);
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Camera_MockSetCards(nc1, Camera_MockGetCard2());
			SignalUI_TriggerLetter(nc1);
			s_ctx.oled_dirty = 1U;
			Serial_SendString("IR Mock Card1 -> ");
			Serial_SendByte((uint8_t)Camera_LetterToChar(nc1));
			Serial_SendString("\r\n");
			break;
		}

		case IR_KEY_100_PLUS:
		case IR_KEY_200_PLUS:
		{
#if (CAMERA_BACKEND_MODE == CAMERA_BACKEND_MOCK)
			int8_t step = (cmd == IR_KEY_100_PLUS) ? (+1) : (-1);
			CamLetter_t nc2 = Comp_CycleLetter(Camera_MockGetCard2(), step);
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Camera_MockSetCards(Camera_MockGetCard1(), nc2);
			SignalUI_TriggerLetter(nc2);
			s_ctx.oled_dirty = 1U;
			Serial_SendString("IR Mock Card2 -> ");
			Serial_SendByte((uint8_t)Camera_LetterToChar(nc2));
			Serial_SendString("\r\n");
#else
			/* Live L/R motor trim: [100+]=+1 (boost R / fix right drift), [200+]=-1 (fix left drift) */
			int8_t nt = (int8_t)(robot_get_right_trim() + ((cmd == IR_KEY_100_PLUS) ? 1 : -1));
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			robot_set_right_trim(nt);
			SignalUI_Trigger(SIG_EVT_TASK_SELECT, (cmd == IR_KEY_100_PLUS) ? 1U : 2U);
			s_ctx.oled_dirty = 1U;
			Serial_SendString("R-Trim -> ");
			Serial_SendSignedInt((int32_t)robot_get_right_trim());
			Serial_SendString("\r\n");
#endif
			break;
		}

		case IR_KEY_CH:
		{
			/* Standby bench test: toggle PA12 electromagnet ON/OFF */
			Electromagnet_Toggle();
			SignalUI_Trigger(Electromagnet_IsOn() ? SIG_EVT_MAG_PICK : SIG_EVT_MAG_DROP, 0);
			s_ctx.oled_dirty = 1U;
			Serial_SendString(Electromagnet_IsOn() ? "IR Standby Magnet: ON\r\n"
			                                       : "IR Standby Magnet: OFF\r\n");
			break;
		}

		case IR_KEY_VOL_MINUS:
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Comp_AdjustExtraTicks(-1);
			SignalUI_Trigger(SIG_EVT_TASK_SELECT, 1U);
			break;

		case IR_KEY_VOL_PLUS:
			*auto_arm = 0U;
			*auto_rem = 0U;
			s_ctx.state = MST_STANDBY;
			Comp_AdjustExtraTicks(+1);
			SignalUI_Trigger(SIG_EVT_TASK_SELECT, 2U);
			break;

		default:
			break;
	}
}

/* =========================================================================
 * Main Competition Application Loop
 * ========================================================================= */
void Competition_Run(void)
{
	uint8_t  oled_ok = 0;
	uint8_t  auto_arm = (COMP_AUTO_START_TICKS > 0U) ? 1U : 0U;
	uint16_t auto_rem = COMP_AUTO_START_TICKS;

	uint16_t btn_start_ticks = 0;
	uint8_t  btn_start_wait_rel = 0;
	uint16_t btn_mode_ticks = 0;
	uint8_t  btn_mode_wait_rel = 0;
	uint8_t  ui_div = 0;
	uint8_t  ir_cmd = 0;

	NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);

	Electromagnet_Init();         /* PA12 push-pull, glitch-free OFF */
	robot_Init();                 /* TIM4 PWM motors (PB6~PB9), stopped */
	SignalUI_Init();              /* PB0 buzzer + PC13 LED */
	Track_Init();                 /* Front 8-IR (PA0~PA7) */
	RearIr4_Init();               /* Rear 4-IR (scheme 0: PA15/PB3/PB4/PB5; scheme 1: PB14/PB15/PB4/PB5) */
	Comp_Buttons_Init();          /* Physical Start/Mode buttons */
	Serial_Init(115200);          /* CH340C UART1 (PA9/PA10, 115200) */
	oled_ok = OLED_Init();        /* 0.96" IIC OLED */
	Camera_Init();                /* Reserved Camera interface (MOCK or USART3) */
	IrRemote_Init();              /* Non-blocking NEC IR Remote (PA8 + TIM3 1us) */
	Timer2_Init();                /* 10ms (100Hz) real-time control tick */

	s_ctx.task = COMP_DEFAULT_TASK;
	s_ctx.state = MST_STANDBY;
	s_ctx.card1 = CAM_LETTER_NONE;
	s_ctx.card2 = CAM_LETTER_NONE;
	s_ctx.active_dest = CAM_LETTER_NONE;
	s_ctx.t1_extra_ticks = COMP_T1_E_EXTRA_TICKS;
	s_ctx.zone_extra_ticks = COMP_ZONE_POST_REAR_TICKS;
	s_ctx.oled_dirty = 1U;
	Comp_ResetStateCounters();

	SignalUI_Trigger(SIG_EVT_TASK_SELECT, (uint8_t)s_ctx.task);
	Comp_PrintHelp();
	Serial_SendString(oled_ok ? "OLED (" OLED_PIN_DESC_STR "): ACK OK\r\n"
	                          : "OLED (" OLED_PIN_DESC_STR "): NO ACK\r\n");

	while (1)
	{
		/* 1. Process UART1 debug & control commands */
		while (Serial_HasRxByte())
		{
			uint8_t ch = Serial_ReadByte();
			if (ch >= '1' && ch <= '5')
			{
				if (s_ctx.state == MST_STANDBY || s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR)
				{
					auto_arm = 0U;
					auto_rem = 0U;
					s_ctx.state = MST_STANDBY;
					Comp_SelectTask((CompTask_t)(ch - '0'));
				}
			}
			else if (ch == 's' || ch == 'S' || ch == 'g' || ch == 'G')
			{
				auto_arm = 0U;
				auto_rem = 0U;
				if (s_ctx.state == MST_STANDBY)
				{
					Comp_StartMission();
				}
				else if (s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR)
				{
					Comp_AbortToStandby(0U);
				}
				else
				{
					Comp_AbortToStandby(1U);
				}
			}
			else if (ch == '0' || ch == 'x' || ch == 'X')
			{
				auto_arm = 0U;
				auto_rem = 0U;
				Comp_AbortToStandby(1U);
			}
			else if (ch == 'm' || ch == 'M')
			{
				SignalUI_SetBuzzerEnable(SignalUI_GetBuzzerEnable() ? 0U : 1U);
				s_ctx.oled_dirty = 1U;
				Serial_SendString(SignalUI_GetBuzzerEnable() ? "Buzzer: ON\r\n" : "Buzzer: MUTED\r\n");
			}
			else if (ch == 'a' || ch == 'b' || ch == 'c' || ch == 'd')
			{
				CamLetter_t l = Camera_CharToLetter(ch);
				if (Camera_GetState() == CAM_ST_BUSY)
				{
					/* Live camera injection while scanning! */
					Camera_InjectLetter(l);
					Serial_SendString("[CAM INJECT] ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
				else
				{
					/* In standby: set preset Mock Card 1 */
					Camera_MockSetCards(l, Camera_MockGetCard2());
					s_ctx.oled_dirty = 1U;
					Serial_SendString("Mock Card1 -> ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
			}
			else if (ch == 'A' || ch == 'B' || ch == 'C' || ch == 'D')
			{
				CamLetter_t l = Camera_CharToLetter(ch);
				if (Camera_GetState() == CAM_ST_BUSY)
				{
					Camera_InjectLetter(l);
					Serial_SendString("[CAM INJECT] ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
				else
				{
					/* In standby: set preset Mock Card 2 */
					Camera_MockSetCards(Camera_MockGetCard1(), l);
					s_ctx.oled_dirty = 1U;
					Serial_SendString("Mock Card2 -> ");
					Serial_SendByte((uint8_t)Camera_LetterToChar(l));
					Serial_SendString("\r\n");
				}
			}
			else if ((ch == '+') || (ch == '-'))
			{
				Comp_AdjustExtraTicks((ch == '+') ? 1 : -1);
			}
			else if ((ch == ']') || (ch == '['))
			{
				robot_set_right_trim((int8_t)(robot_get_right_trim() + ((ch == ']') ? 1 : -1)));
				s_ctx.oled_dirty = 1U;
				Serial_SendString("R-Trim -> ");
				Serial_SendSignedInt((int32_t)robot_get_right_trim());
				Serial_SendString("\r\n");
			}
			else if (ch == '?')
			{
				Comp_PrintHelp();
			}
		}

		/* 1b. Process Non-Blocking NEC IR Remote commands (PA8) */
		if (IrRemote_PopKey(&ir_cmd))
		{
			Comp_HandleIrKey(ir_cmd, &auto_arm, &auto_rem);
		}

		/* 2. Fixed 10ms (100Hz) hard real-time control tick */
		if (g_track_tick_flag)
		{
			g_track_tick_flag = 0;

			SignalUI_Tick10ms();
			Camera_Tick10ms();
			IrRemote_Tick10ms();

			/* 2a. Poll physical buttons (non-blocking) */
#if (REAR_IR4_PIN_SCHEME == 0)
			/* PB15: Start / Emergency Stop */
			if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_15) == Bit_RESET)
			{
				if (!btn_start_wait_rel)
				{
					if (++btn_start_ticks >= COMP_BTN_DEBOUNCE_TICKS)
					{
						btn_start_wait_rel = 1U;
						btn_start_ticks = 0;
						auto_arm = 0U;
						auto_rem = 0U;
						if (s_ctx.state == MST_STANDBY)      Comp_StartMission();
						else if (s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR) Comp_AbortToStandby(0U);
						else                                 Comp_AbortToStandby(1U);
					}
				}
			}
			else
			{
				btn_start_ticks = 0;
				btn_start_wait_rel = 0;
			}

			/* PB14: Select Task 1..5 in standby */
			if (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_14) == Bit_RESET)
			{
				if (!btn_mode_wait_rel)
				{
					if (++btn_mode_ticks >= COMP_BTN_DEBOUNCE_TICKS)
					{
						btn_mode_wait_rel = 1U;
						btn_mode_ticks = 0;
						if (s_ctx.state == MST_STANDBY || s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR)
						{
							uint8_t nxt = (uint8_t)s_ctx.task + 1U;
							if (nxt > 5U) nxt = 1U;
							auto_arm = 0U;
							auto_rem = 0U;
							s_ctx.state = MST_STANDBY;
							Comp_SelectTask((CompTask_t)nxt);
						}
					}
				}
			}
			else
			{
				btn_mode_ticks = 0;
				btn_mode_wait_rel = 0;
			}
#else
			/* PA15 (Baseboard S1): Short press=Start/Stop, Long press (standby)=Switch Task */
			if (GPIO_ReadInputDataBit(GPIOA, GPIO_Pin_15) == Bit_RESET)
			{
				if (btn_start_ticks < 1000U) btn_start_ticks++;
				if ((!btn_start_wait_rel) && (s_ctx.state == MST_STANDBY) &&
				    (btn_start_ticks >= COMP_BTN_LONG_TICKS))
				{
					uint8_t nxt = (uint8_t)s_ctx.task + 1U;
					if (nxt > 5U) nxt = 1U;
					btn_start_wait_rel = 1U;
					auto_arm = 0U;
					auto_rem = 0U;
					Comp_SelectTask((CompTask_t)nxt);
				}
				else if ((!btn_start_wait_rel) && (s_ctx.state != MST_STANDBY) &&
				         (btn_start_ticks >= COMP_BTN_DEBOUNCE_TICKS))
				{
					/* Instant E-stop while running or reset from DONE/ERROR */
					btn_start_wait_rel = 1U;
					if (s_ctx.state == MST_DONE || s_ctx.state == MST_ERROR) Comp_AbortToStandby(0U);
					else Comp_AbortToStandby(1U);
				}
			}
			else
			{
				if ((!btn_start_wait_rel) && (s_ctx.state == MST_STANDBY) &&
				    (btn_start_ticks >= COMP_BTN_DEBOUNCE_TICKS))
				{
					auto_arm = 0U;
					auto_rem = 0U;
					Comp_StartMission();
				}
				btn_start_ticks = 0;
				btn_start_wait_rel = 0;
			}
			(void)btn_mode_ticks;
			(void)btn_mode_wait_rel;
#endif

			/* 2b. Optional untethered power-on auto-start countdown */
			if ((s_ctx.state == MST_STANDBY) && auto_arm)
			{
				if (auto_rem > 0U)
				{
					auto_rem--;
				}
				if (auto_rem == 0U)
				{
					auto_arm = 0U;
					Comp_StartMission();
				}
			}

			/* 2c. Advance active mission state machine */
			if (s_ctx.state == MST_TASK5_ACTIVE)
			{
				Task5Result_t result = Task5_Tick10ms();
				if (result == TASK5_DONE) s_ctx.state = MST_DONE;
				else if (result == TASK5_ERROR) s_ctx.state = MST_ERROR;
			}
			else
			{
				Comp_Step10ms();
			}

			/* 2d. Refresh OLED ONLY when stationary (STANDBY or scanning) - ZERO I2C blocking while moving! */
			if (s_ctx.state == MST_STANDBY)
			{
				ui_div++;
				if (s_ctx.oled_dirty || (ui_div >= 15U))
				{
					ui_div = 0;
					s_ctx.oled_dirty = 0;
					SignalUI_OLED_DrawStandby((uint8_t)s_ctx.task,
					                          Comp_TaskTag7(s_ctx.task),
					                          Camera_MockGetCard1(),
					                          Camera_MockGetCard2(),
					                          Irtracking8_ReadLineMask(),
					                          RearIr4_ReadLineMask(),
					                          (s_ctx.task == COMP_TASK_1_E_PARK) ? s_ctx.t1_extra_ticks :
					                          ((s_ctx.task == COMP_TASK_5_ADV2_TRANSFER) ? T5_POST_REAR_TICKS : s_ctx.zone_extra_ticks),
					                          auto_arm ? auto_rem : 0U,
					                          SignalUI_GetBuzzerEnable());
				}
			}
			else if (s_ctx.state == MST_SCAN_CARD1)
			{
				ui_div++;
				if (ui_div >= 50U) /* 2 Hz live timer while stationary waiting for camera */
				{
					ui_div = 0;
					SignalUI_OLED_DrawPhase((uint8_t)s_ctx.task, Comp_PhaseText16(s_ctx.state),
					                        s_ctx.card1, s_ctx.card2,
					                        Electromagnet_IsOn(), s_ctx.mission_ticks);
				}
			}
			else
			{
				ui_div = 0;
				s_ctx.oled_dirty = 0;
			}
		}
	}
}
