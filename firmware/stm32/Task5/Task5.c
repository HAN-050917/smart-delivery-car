/* Independent task 5 mission, from Task5_YJunction_Test.hex (D5530834).
 * Physical I/O and the 10 ms tick belong to the board. Route state, thresholds,
 * line controllers and the two card requests are confined to this module.
 */
#include "Task5.h"
#include "Task5Config.h"
#include "Task5Track.h"
#include "Task5Rear.h"
#include "Camera.h"
#include "robot.h"
#include "Irtracking8.h"
#include "Electromagnet.h"
#include "Serial.h"
#include "SignalUI.h"
#include "IrRemote.h"

/* Limit size optimization to this controller on Keil ARMCC 5. */
#if defined(__CC_ARM)
#pragma O2
#endif

#define T5_ID 5U
#define T5_USE_SPIN ((T5_TURN_MODE == T5_TURN_YFORK_SPIN120) || T5_ALLOW_ADJACENT)

/* Route plan from Start S to a target zone A/B/C/D */
typedef struct
{
	int8_t      tmain_turn_dir;     /* -1 = Turn LEFT (to Y_AB), +1 = Turn RIGHT (to Y_CD) */
	T5TrackBias_t yfork_bias;         /* T5_TRACK_BIAS_LEFT (B/D) or T5_TRACK_BIAS_RIGHT (A/C) */
} T5StartRoute_t;

/* Route plan from Zone 1 (src) to ANY other Zone 2 (dst != src; supports all 12 pairs!) */
typedef struct
{
	uint8_t     is_adjacent;        /* 1 = sibling branch (A<->B or C<->D: direct 120-deg turn into branch) */
	int8_t      yfork_spin120_dir;  /* -1 = Spin LEFT (CCW), +1 = Spin RIGHT (CW) at origin Y-fork */
	T5RearBias_t kturn_rev_bias;     /* Sibling K-turn reverse bias into sibling (A/C=LEFT->B/D, B/D=RIGHT->A/C) */
	T5TrackBias_t kturn_exit_y_bias;  /* Sibling K-turn forward exit bias onto spine (A/C=RIGHT, B/D=LEFT) */
	T5TrackBias_t cross_tmain_bias;   /* Bias to ignore S-curve at T_main: LEFT (AB->CD), RIGHT (CD->AB) */
	uint8_t     tmain_side_is_right;/* 1 = S-curve sticks out on RIGHT (AB->CD), 0 = LEFT (CD->AB) */
	T5TrackBias_t dest_yfork_bias;    /* Destination Y-fork bias: LEFT (B/D), RIGHT (A/C) */
} T5TransferRoute_t;

typedef enum
{
	T5S_STANDBY = 0,

	/* Recognition & announcement */
	T5S_SCAN_CARD1,
	T5S_SHOW_CARD1,

#if (T5_CARRY_FIRST_PLATE == 1)
	T5S_START_PICK_ADV,
	T5S_START_PICK_BRAKE,
	T5S_START_PICK_HOLD,
#endif

	/* Leg 1 navigation: S -> T_main -> Y_1 -> Target 1 */
	T5S_LEG1_TO_TMAIN,
	T5S_LEG1_TMAIN_NUDGE,
	T5S_LEG1_TMAIN_TURN90,
	T5S_LEG1_TURN90_BRAKE,

	/* Shared Spine -> Y-fork (Closed-Loop 60-deg Turn) -> Branch -> Stop-bar navigation */
	T5S_SPINE_TO_YFORK,
	T5S_YFORK_NUDGE,
	T5S_YFORK_TURN60,
	T5S_YFORK_BRAKE,
	T5S_BRANCH_TO_STOPBAR,

	/* Unload only at the second destination. */
	T5S_UNLOAD_ENTRY,
	T5S_UNLOAD_BRAKE_DROP,
	T5S_UNLOAD_SETTLE,
	T5S_UNLOAD_BACKOFF,

	/* Task 5 (Adv 2) Zone 1 handling: scan Card 2, optional drop 1, energized sweep pick 2 */
	T5S_SCAN_NUDGE,
	T5S_SCAN_CARD2,
	T5S_SHOW_CARD2,
#if (T5_CARRY_FIRST_PLATE == 1)
	T5S_DROP1_ADV,
	T5S_DROP1_SETTLE,
#endif
	T5S_PICK2_MAG_ON,
	T5S_PICK2_SWEEP,
	T5S_PICK2_HOLD,

	/* Task 5 (Adv 2) Leg 2: Y-fork 120-deg spin OR Sibling-Stopbar K-Turn -> Cross T_main */
#if T5_USE_SPIN
	T5S_REV_TO_YFORK,
	T5S_REV_CENTER_Y,
	T5S_REV_BRAKE,
	T5S_SPIN120,
	T5S_SPIN120_BRAKE,
#endif
	T5S_KTURN_REV_Y,       /* Reverse off the pickup bar and find the first rear widening */
	T5S_KTURN_REV_TURN,    /* Steer into the sibling, then reacquire its line on X2/X3 */
	T5S_KTURN_REV_BAR,     /* Reverse down sibling stem until Rear 4-IR scans sibling stop-bar */
	T5S_KTURN_BRAKE,       /* Brake 250ms cleanly at sibling stop-bar -> switch to forward */
	T5S_KTURN_EXIT_Y,      /* Forward out of sibling across Y-fork onto main spine */
	T5S_CROSS_TMAIN,

	/* Terminal states */
	T5S_DONE,
	T5S_ERROR
} T5State_t;

typedef struct
{
	T5State_t      state;
	uint8_t             leg_index;          /* 1 = from Start S, 2 = Adv2 transfer leg */
	CamLetter_t         card1;
	CamLetter_t         card2;
	CamLetter_t         active_dest;        /* Current navigation destination */
	T5StartRoute_t    leg1_route;
	T5TransferRoute_t leg2_route;

	uint32_t            mission_ticks;      /* Total elapsed ticks since Start */
	uint32_t            state_ticks;        /* Ticks spent in current state */

	/* Sensor edge / latch helpers */
	uint8_t             f_latch_mask;
	uint8_t             f_latch_age;
	uint8_t             r_latch_mask;
	uint8_t             r_latch_age;
	uint8_t             debounce_cnt;
	uint8_t             sub_flag;           /* Stage sub-flag (e.g. rear saw stop-bar) */
	uint8_t             yfork_seen;         /* 1 once Y-fork widening/split was observed */
	uint8_t             yfork_clear_cnt;
	uint8_t             yfork_peak_cnt;     /* Peak front sensor count during the current Y approach */
	uint8_t             sib_peak_cnt;       /* Peak simultaneous rear count after enabling the sibling bar */
	uint16_t            spine_total_ticks;  /* Cumulative spine ticks (preserved across false-alarm aborts!) */
	uint8_t             front_white_cnt;    /* Counts all-white front ticks (verifies real T_main / stop-bar!) */
	uint8_t             front_line_cnt;     /* Counts continuous narrow-line ticks (aborts false T_main/bar!) */
	uint8_t             scan_retry_cnt;

	uint8_t             scan_ui_ticks;
} T5Ctx_t;

static T5Ctx_t s_t5;

static T5TrackBias_t T5_GetActiveYBias(void)
{
	return (s_t5.leg_index >= 2U)
	       ? s_t5.leg2_route.dest_yfork_bias
	       : s_t5.leg1_route.yfork_bias;
}

/* =========================================================================
 * Pure Route Planning Logic (Verified against 170cm x 320cm map geometry)
 * ========================================================================= */
static uint8_t T5_IsNonAdjacentPair(CamLetter_t src, CamLetter_t dst)
{
	uint8_t src_ab = (src == CAM_LETTER_A || src == CAM_LETTER_B) ? 1U : 0U;
	uint8_t src_cd = (src == CAM_LETTER_C || src == CAM_LETTER_D) ? 1U : 0U;
	uint8_t dst_ab = (dst == CAM_LETTER_A || dst == CAM_LETTER_B) ? 1U : 0U;
	uint8_t dst_cd = (dst == CAM_LETTER_C || dst == CAM_LETTER_D) ? 1U : 0U;

	/* Valid non-adjacent transfer always crosses the spine: {A,B} <-> {C,D} */
	if ((src_ab && dst_cd) || (src_cd && dst_ab))
	{
		return 1U;
	}
	return 0U;
}

static uint8_t T5_PlanFromStart(CamLetter_t dst, T5StartRoute_t *plan)
{
	if (plan == 0)
	{
		return 0U;
	}
	switch (dst)
	{
		case CAM_LETTER_A:
			plan->tmain_turn_dir = -1;               /* Left onto Y_AB spine */
			plan->yfork_bias     = T5_TRACK_BIAS_RIGHT; /* A is right branch of Y_AB */
			return 1U;
		case CAM_LETTER_B:
			plan->tmain_turn_dir = -1;               /* Left onto Y_AB spine */
			plan->yfork_bias     = T5_TRACK_BIAS_LEFT;  /* B is left branch of Y_AB */
			return 1U;
		case CAM_LETTER_C:
			plan->tmain_turn_dir = +1;               /* Right onto Y_CD spine */
			plan->yfork_bias     = T5_TRACK_BIAS_RIGHT; /* C is right branch of Y_CD */
			return 1U;
		case CAM_LETTER_D:
			plan->tmain_turn_dir = +1;               /* Right onto Y_CD spine */
			plan->yfork_bias     = T5_TRACK_BIAS_LEFT;  /* D is left branch of Y_CD */
			return 1U;
		default:
			return 0U;
	}
}

static uint8_t T5_PlanTransfer(CamLetter_t src, CamLetter_t dst, T5TransferRoute_t *plan)
{
	if ((plan == 0) || (src == CAM_LETTER_NONE) || (dst == CAM_LETTER_NONE) || (src == dst))
	{
		return 0U;
	}

	/* Handle sibling-branch adjacent transfers (A<->B, C<->D): direct 120-deg turn at origin Y-fork */
	if (!T5_IsNonAdjacentPair(src, dst))
	{
		plan->is_adjacent         = 1U;
		plan->yfork_spin120_dir   = (src == CAM_LETTER_A || src == CAM_LETTER_C) ? (-1) : (+1);
		plan->kturn_rev_bias      = T5_REAR4_BIAS_CENTER;
		plan->kturn_exit_y_bias   = T5_TRACK_BIAS_CENTER;
		plan->cross_tmain_bias    = T5_TRACK_BIAS_CENTER;
		plan->tmain_side_is_right = 0U;
		plan->dest_yfork_bias     = T5_TRACK_BIAS_CENTER;
		return 1U;
	}

	plan->is_adjacent = 0U;

	/* 1. Turn & Sibling-K-Turn directions at origin Y-fork onto the main spine */
	switch (src)
	{
		case CAM_LETTER_A:
			plan->yfork_spin120_dir   = +1;               /* CW Right +120 deg -> down spine */
			plan->kturn_rev_bias      = T5_REAR4_BIAS_LEFT;  /* Reverse LEFT from A into sibling B */
			plan->kturn_exit_y_bias   = T5_TRACK_BIAS_RIGHT; /* Forward RIGHT out of B onto spine */
			plan->cross_tmain_bias    = T5_TRACK_BIAS_LEFT;  /* Ignore RIGHT S-curve at T_main */
			plan->tmain_side_is_right = 1U;
			break;
		case CAM_LETTER_B:
			plan->yfork_spin120_dir   = -1;               /* CCW Left -122 deg -> down spine */
			plan->kturn_rev_bias      = T5_REAR4_BIAS_RIGHT; /* Reverse RIGHT from B into sibling A */
			plan->kturn_exit_y_bias   = T5_TRACK_BIAS_LEFT;  /* Forward LEFT out of A onto spine */
			plan->cross_tmain_bias    = T5_TRACK_BIAS_LEFT;  /* Ignore RIGHT S-curve at T_main */
			plan->tmain_side_is_right = 1U;
			break;
		case CAM_LETTER_C:
			plan->yfork_spin120_dir   = +1;               /* CW Right +117 deg -> up spine */
			plan->kturn_rev_bias      = T5_REAR4_BIAS_LEFT;  /* Reverse LEFT from C into sibling D */
			plan->kturn_exit_y_bias   = T5_TRACK_BIAS_RIGHT; /* Forward RIGHT out of D onto spine */
			plan->cross_tmain_bias    = T5_TRACK_BIAS_RIGHT; /* Ignore LEFT S-curve at T_main */
			plan->tmain_side_is_right = 0U;
			break;
		case CAM_LETTER_D:
			plan->yfork_spin120_dir   = -1;               /* CCW Left -125 deg -> up spine */
			plan->kturn_rev_bias      = T5_REAR4_BIAS_RIGHT; /* Reverse RIGHT from D into sibling C */
			plan->kturn_exit_y_bias   = T5_TRACK_BIAS_LEFT;  /* Forward LEFT out of C onto spine */
			plan->cross_tmain_bias    = T5_TRACK_BIAS_RIGHT; /* Ignore LEFT S-curve at T_main */
			plan->tmain_side_is_right = 0U;
			break;
		default:
			return 0U;
	}

	/* 2. Destination Y-fork branch selection bias */
	if (dst == CAM_LETTER_B || dst == CAM_LETTER_D)
	{
		plan->dest_yfork_bias = T5_TRACK_BIAS_LEFT;
	}
	else
	{
		plan->dest_yfork_bias = T5_TRACK_BIAS_RIGHT;
	}
	return 1U;
}

/* =========================================================================
 * Helper Utilities
 * ========================================================================= */
static const char *T5_PhaseText16(T5State_t st)
{
	switch (st)
	{
		case T5S_SCAN_CARD1:        return "SCAN CARD 1...  ";
		case T5S_SHOW_CARD1:        return "CARD 1 LOCKED!  ";
#if (T5_CARRY_FIRST_PLATE == 1)
		case T5S_START_PICK_ADV:    return "PICK1: ADVANCE  ";
		case T5S_START_PICK_BRAKE:
		case T5S_START_PICK_HOLD:   return "PICK1: MAG ON!  ";
#endif
		case T5S_LEG1_TO_TMAIN:     return "LEG1: S->TMAIN  ";
		case T5S_LEG1_TMAIN_NUDGE:
		case T5S_LEG1_TMAIN_TURN90:
		case T5S_LEG1_TURN90_BRAKE: return "LEG1: TURN 90   ";
		case T5S_SPINE_TO_YFORK:    return "NAV: SPINE->Y   ";
		case T5S_YFORK_NUDGE:
		case T5S_YFORK_TURN60:
		case T5S_YFORK_BRAKE:       return "NAV: YFORK T60  ";
		case T5S_BRANCH_TO_STOPBAR: return "NAV: BRANCH->BAR";
		case T5S_UNLOAD_ENTRY:      return "UNLOAD: ENTER   ";
		case T5S_UNLOAD_BRAKE_DROP:
		case T5S_UNLOAD_SETTLE:     return "UNLOAD: MAG OFF ";
		case T5S_UNLOAD_BACKOFF:    return "UNLOAD: BACKOFF ";
		case T5S_SCAN_NUDGE:
		case T5S_SCAN_CARD2:   return "SCAN CARD 2...  ";
		case T5S_SHOW_CARD2:   return "CARD 2 LOCKED!  ";
#if (T5_CARRY_FIRST_PLATE == 1)
		case T5S_DROP1_ADV:
		case T5S_DROP1_SETTLE: return "Z1: DROP PLATE1 ";
#endif
		case T5S_PICK2_MAG_ON: return "Z1: MAG ON!     ";
		case T5S_PICK2_SWEEP:  return "Z1: SWEEP PICK2 ";
		case T5S_PICK2_HOLD:   return "Z1: PICK2 LOCK! ";
#if T5_USE_SPIN
		case T5S_REV_TO_YFORK: return "Z1: REV->YFORK  ";
		case T5S_REV_CENTER_Y:
		case T5S_REV_BRAKE:    return "Z1: CENTER YFORK";
		case T5S_SPIN120:
		case T5S_SPIN120_BRAKE:return "YFORK: SPIN 120 ";
#endif
		case T5S_KTURN_REV_Y:  return "KTURN: FIND Y   ";
		case T5S_KTURN_REV_TURN:
			return (s_t5.leg2_route.kturn_rev_bias == T5_REAR4_BIAS_LEFT)
			       ? "KTURN: REV LEFT " : "KTURN: REV RIGHT";
		case T5S_KTURN_REV_BAR:return "KTURN: TRACK SIB";
		case T5S_KTURN_BRAKE:  return "KTURN: FWD GEAR ";
		case T5S_KTURN_EXIT_Y: return "KTURN: OUT->SPN ";
		case T5S_CROSS_TMAIN:  return "LEG2: CROSS T_M ";
		case T5S_DONE:              return "*** COMPLETE ***";
		case T5S_ERROR:             return "!! FAULT STOP !!";
		default:                    return "STANDBY         ";
	}
}

/* Differential-preserving anti-stiction breakaway launch pulse:
 * Boosts both wheels equally ONLY when max(|l|, |r|) < min_pwm during the first boost_ticks,
 * so static friction is cleanly overcome (fixes "car sits still until pushed"!) without
 * ever distorting PID differential steering torque!
 */
static void T5_ApplyLaunchBoost(int16_t *l_pwm, int16_t *r_pwm, uint32_t ticks,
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
static uint8_t T5_CheckRearStopBar(uint8_t r_mask, uint8_t r_cnt)
{
	if ((r_cnt >= 3U) || ((r_mask & 0x09U) == 0x09U))
	{
		return 1U;
	}
	if (r_cnt >= 2U)
	{
		s_t5.r_latch_mask |= r_mask;
		s_t5.r_latch_age = 0;
		if ((s_t5.r_latch_mask & 0x09U) == 0x09U)
		{
			return 1U;
		}
	}
	else if (s_t5.r_latch_mask != 0U)
	{
		s_t5.r_latch_age++;
		if (s_t5.r_latch_age >= 10U)
		{
			s_t5.r_latch_mask = 0;
		}
	}
	return 0U;
}

/* Transverse bar check: >=5 black OR >=4 spanning both left (X1~X3) and right (X6~X8) */
static uint8_t T5_IsFrontTransverseBar(uint8_t mask, uint8_t cnt)
{
	if (cnt >= T5_STOPBAR_MIN_CNT)
	{
		return 1U;
	}
	if ((cnt >= 4U) && ((mask & 0xE0U) != 0U) && ((mask & 0x07U) != 0U))
	{
		return 1U;
	}
	return 0U;
}

/* Bit span from leftmost active sensor to rightmost active sensor (0..8). */
static uint8_t T5_BitSpan8(uint8_t mask)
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
			if (i < lo) lo = i;
			hi = i;
		}
	}
	return (uint8_t)(hi - lo + 1U);
}

/* Shared first/second destination Y signature: broad activation or separated fork arms.
 * The caller requires this signature on consecutive 10ms samples.
 */
static uint8_t T5_IsYForkWideActivation(uint8_t mask, uint8_t active_cnt)
{
	if (active_cnt >= T5_YFORK_DETECT_MIN_CNT)
	{
		return 1U;
	}
	if ((active_cnt >= T5_YFORK_SPLIT_MIN_CNT) && T5Track_HasSplitFork(mask) &&
	    (T5_BitSpan8(mask) >= T5_YFORK_SPLIT_MIN_SPAN))
	{
		return 1U;
	}
	return 0U;
}

#if (T5_CARRY_FIRST_PLATE == 1)
/* Gentle straight crawl with minor guide-line trim if a narrow 1..3 bit line is present */
static void T5_DriveStraightGuided(int16_t base_l, int16_t base_r, uint8_t f_mask, uint8_t apply_soft)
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
		T5_ApplyLaunchBoost(&l_pwm, &r_pwm, s_t5.state_ticks, T5_LAUNCH_MIN_PWM, T5_LAUNCH_BOOST_TICKS);
	}
	robot_set_motor(l_pwm, r_pwm);
}

#endif

/* The tail moves toward the slower wheel when both sides reverse.
 * Keep this command independent of the centroid while crossing the wide fork.
 */
static void T5_DriveSiblingTurn(void)
{
	if (s_t5.leg2_route.kturn_rev_bias == T5_REAR4_BIAS_LEFT)
	{
		robot_set_motor(-T5_KTURN_REV_INNER_PWM, -T5_KTURN_REV_OUTER_PWM);
	}
	else
	{
		robot_set_motor(-T5_KTURN_REV_OUTER_PWM, -T5_KTURN_REV_INNER_PWM);
	}
}

static uint8_t T5_RearCenterLine(uint8_t mask)
{
	return (mask == 0x02U) || (mask == 0x04U) || (mask == 0x06U);
}

static void T5_ResetStateCounters(void)
{
	s_t5.state_ticks = 0;
	s_t5.f_latch_mask = 0;
	s_t5.f_latch_age = 0;
	s_t5.r_latch_mask = 0;
	s_t5.r_latch_age = 0;
	s_t5.debounce_cnt = 0;
	s_t5.sub_flag = 0;
	s_t5.yfork_seen = 0;
	s_t5.yfork_clear_cnt = 0;
	s_t5.yfork_peak_cnt = 0;
	s_t5.sib_peak_cnt = 0;
	s_t5.front_white_cnt = 0;
	s_t5.front_line_cnt = 0;
}

static void T5_EnterState(T5State_t next_st, uint8_t log_and_oled)
{
	s_t5.state = next_st;
	T5_ResetStateCounters();
	if (log_and_oled)
	{

		Serial_SendString("[STATE] ");
		Serial_SendString(T5_PhaseText16(next_st));
		Serial_SendString(" T=");
		Serial_SendSignedInt((int32_t)(s_t5.mission_ticks / 10U));
		Serial_SendString("0ms\r\n");
	}
}

/* Dynamic speed profile selector:
 *   0: S-curve cruise (fast straightaway, 3-tier curvature slowdown)
 *   1: Spine brisk departure after T_main 90-deg turn
 *   2: Spine precision slow approach entering Y_AB / Y_CD
 *   3: Branch approach to A/B/C/D stop-bar
 *   4: Adv 2 K-turn smooth 60-deg exit from sibling onto spine
 *   5: Adv 2 brisk spine run crossing T_main
 */
static void T5_SetTrackingSpeed(uint8_t speed_mode)
{
	uint8_t carrying = Electromagnet_IsOn();

	switch (speed_mode)
	{
		case 1U: /* Spine brisk start */
			if (carrying) T5Track_SetSpeed(T5_SPINE_CARRY_FAST_PWM, T5_SPINE_CARRY_CORNER_PWM);
			else          T5Track_SetSpeed(T5_SPINE_FAST_PWM, T5_SPINE_FAST_CORNER_PWM);
			break;

		case 2U: /* Spine Y-fork precision approach */
			if (carrying) T5Track_SetSpeed(T5_SPINE_CARRY_YFORK_PWM, T5_SPINE_CARRY_YFORK_COR_PWM);
			else          T5Track_SetSpeed(T5_SPINE_YFORK_PWM, T5_SPINE_YFORK_CORNER_PWM);
			break;

		case 3U: /* Branch to stop-bar */
			if (carrying) T5Track_SetSpeed(T5_BRANCH_CARRY_PWM, T5_BRANCH_CARRY_CORNER_PWM);
			else          T5Track_SetSpeed(T5_BRANCH_PWM, T5_BRANCH_CORNER_PWM);
			break;

		case 4U: /* K-turn sibling exit */
			T5Track_SetSpeed(T5_KTURN_EXIT_PWM, T5_KTURN_EXIT_CORNER_PWM);
			break;

		case 5U: /* Cross T_main */
			T5Track_SetSpeed(T5_CROSS_TMAIN_PWM, T5_CROSS_TMAIN_CORNER_PWM);
			break;

		default: /* 0: S-curve cruise */
			if (carrying) T5Track_SetSpeed(T5_CARRY_PWM, T5_CARRY_CORNER_PWM);
			else          T5Track_SetSpeed(T5_CRUISE_PWM, T5_CRUISE_CORNER_PWM);
			break;
	}
}

void Task5_Abort(void)
{
	robot_set_motor(0, 0);
	Electromagnet_OFF();
	Camera_Cancel();
	T5Track_Reset();
	T5Track_SetBias(T5_TRACK_BIAS_CENTER);
	T5Track_ResetSpeed();
	T5Rear_SetBias(T5_REAR4_BIAS_CENTER);
	T5Rear_Reset();
	IrRemote_SetEnable(1U);

	s_t5.state = T5S_STANDBY;
	T5_ResetStateCounters();
	s_t5.scan_ui_ticks = 0U;
}

static void T5_FailWithError(const char *reason16)
{
	robot_set_motor(0, 0);
	Electromagnet_OFF();
	Camera_Cancel();
	IrRemote_SetEnable(1U);

	s_t5.state = T5S_ERROR;
	T5_ResetStateCounters();
	SignalUI_Trigger(SIG_EVT_ERROR, 0);
	SignalUI_OLED_DrawError(T5_ID, reason16);
	Serial_SendString("!!! MISSION ERROR: ");
	Serial_SendString(reason16);
	Serial_SendString(" !!!\r\n");
}

static void T5_FinishSuccess(char zone_char)
{
	robot_set_motor(0, 0);
	Electromagnet_OFF();
	Camera_Cancel();
	IrRemote_SetEnable(1U);
	s_t5.state = T5S_DONE;
	T5_ResetStateCounters();
	SignalUI_Trigger(SIG_EVT_ARRIVE_DONE, 0);
	SignalUI_OLED_DrawDone(T5_ID, zone_char, s_t5.card1, s_t5.card2, s_t5.mission_ticks);

	Serial_SendString("*** MISSION T");
	Serial_SendByte((uint8_t)('0' + T5_ID));
	Serial_SendString(" DONE! ZONE=");
	Serial_SendByte((uint8_t)zone_char);
	Serial_SendString(" C1=");
	Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card1));
	Serial_SendString(" C2=");
	Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card2));
	Serial_SendString(" TIME=");
	Serial_SendSignedInt((int32_t)(s_t5.mission_ticks / 100U));
	Serial_SendString(".");
	Serial_SendByte((uint8_t)('0' + ((s_t5.mission_ticks % 100U) / 10U)));
	Serial_SendString("s ***\r\n");
}

void Task5_PrintMode(void)
{
	Serial_SendString("Adv2Mode: ");
#if (T5_CARRY_FIRST_PLATE == 0)
	Serial_SendString("EMPTY Leg-1");
#else
	Serial_SendString("CARRY Plate-1");
#endif
#if (T5_TURN_MODE == T5_TURN_SIBLING_KTURN)
	Serial_SendString(" | K-turn A/B C/D\r\n");
#else
	Serial_SendString(" | Turn: YFORK-SPIN120\r\n");
#endif
}

void Task5_Start(void)
{
	robot_set_motor(0, 0);
	Electromagnet_OFF();
	T5Track_Reset();
	T5Track_SetBias(T5_TRACK_BIAS_CENTER);
	T5Track_ResetSpeed();
	T5Rear_SetBias(T5_REAR4_BIAS_CENTER);
	T5Rear_Reset();

	s_t5.scan_ui_ticks = 0U;
	s_t5.spine_total_ticks = 0U;
	s_t5.leg_index = 1U;
	s_t5.card1 = CAM_LETTER_NONE;
	s_t5.card2 = CAM_LETTER_NONE;
	s_t5.active_dest = CAM_LETTER_NONE;
	s_t5.mission_ticks = 0;
	s_t5.scan_retry_cnt = 0;

#if (T5_IR_LOCK_ON_RUN == 1)
	/* Strict competition mode: disable IR reception once started to prevent stray IR interference */
	IrRemote_SetEnable(0U);
#endif

	SignalUI_Trigger(SIG_EVT_START, 0);
	Serial_SendString("\r\n>>> START TASK 5 [ADV2-2X] <<<\r\n");
	Camera_RequestRecognize(1U, T5_CAM_TIMEOUT_TICKS);
	SignalUI_Trigger(SIG_EVT_RECOGNIZING, 0);
	T5_EnterState(T5S_SCAN_CARD1, 1U);
	SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
	                        s_t5.card1, s_t5.card2, 0U, 0U);
}

/* =========================================================================
 * 10ms Core Mission State Machine Step
 * ========================================================================= */
static void T5_Step10ms(void)
{
	uint8_t f_mask = Irtracking8_ReadLineMask();
	uint8_t f_cnt  = T5Track_CountBits8(f_mask);
	uint8_t r_mask = T5Ir4_ReadLineMask();
	uint8_t r_cnt  = T5Ir4_CountBits(r_mask);

	if ((s_t5.state != T5S_STANDBY) && (s_t5.state != T5S_DONE) && (s_t5.state != T5S_ERROR))
	{
		s_t5.mission_ticks++;
	}
	s_t5.state_ticks++;

	switch (s_t5.state)
	{
		case T5S_STANDBY:
		case T5S_DONE:
		case T5S_ERROR:
			robot_set_motor(0, 0);
			break;

		/* Recognize card 1 at the starting point. */
		case T5S_SCAN_CARD1:
		{
			CamState_t cs = Camera_GetState();
			robot_set_motor(0, 0);

			if (cs == CAM_ST_READY)
			{
				s_t5.card1 = Camera_GetResult();
				s_t5.active_dest = s_t5.card1;
				SignalUI_TriggerLetter(s_t5.card1);
				SignalUI_OLED_DrawLetterBanner(1U, s_t5.card1, s_t5.mission_ticks);

				Serial_SendString(">>> CARD 1 RECOGNIZED: ");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card1));
				Serial_SendString(" (Conf=");
				Serial_SendSignedInt((int32_t)Camera_GetConfidence());
				Serial_SendString(")\r\n");

				T5_EnterState(T5S_SHOW_CARD1, 0U);
			}
			else if (cs == CAM_ST_TIMEOUT)
			{
				T5_FailWithError("CAM1 TIMEOUT!   ");
			}
			break;
		}

		case T5S_SHOW_CARD1:
		{
			robot_set_motor(0, 0);

			/* Wait until the 1..4 distinct letter beeps finish cleanly */
			if ((s_t5.state_ticks >= T5_LETTER_ANNOUNCE_MIN_TICKS) && (!SignalUI_IsPatternBusy()))
			{
				if (!T5_PlanFromStart(s_t5.card1, &s_t5.leg1_route))
				{
					T5_FailWithError("BAD CARD1 ROUTE ");
					break;
				}

				Serial_SendString("[PLAN LEG1] S->");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card1));
				Serial_SendString(" | T_main=");
				Serial_SendString((s_t5.leg1_route.tmain_turn_dir < 0) ? "LEFT" : "RIGHT");
				Serial_SendString(" | Y_fork=");
				Serial_SendString((s_t5.leg1_route.yfork_bias == T5_TRACK_BIAS_LEFT) ? "LEFT\r\n" : "RIGHT\r\n");

#if (T5_CARRY_FIRST_PLATE == 1)
				T5_EnterState(T5S_START_PICK_ADV, 1U);
#else
				T5Track_Reset();
				T5Track_SetBias(T5_TRACK_BIAS_CENTER);
				T5_SetTrackingSpeed(0);
				T5_EnterState(T5S_LEG1_TO_TMAIN, 1U);
#endif
				SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
				                        s_t5.card1, s_t5.card2, 0U, s_t5.mission_ticks);
			}
			break;
		}

#if (T5_CARRY_FIRST_PLATE == 1)
		/* Optional pickup at S. */
		case T5S_START_PICK_ADV:
		{
			T5_DriveStraightGuided(T5_CRAWL_PWM_L, T5_CRAWL_PWM_R, f_mask, 1U);
			if (s_t5.state_ticks >= T5_START_PICK_ADV_TICKS)
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_START_PICK_BRAKE, 0U);
			}
			break;
		}

		case T5S_START_PICK_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_MAG_PRE_BRAKE_TICKS)
			{
				/* Staggered energization while stationary prevents 2x14500 brownout */
				Electromagnet_ON();
				SignalUI_Trigger(SIG_EVT_MAG_PICK, 0);
				T5_EnterState(T5S_START_PICK_HOLD, 1U);
				SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
				                        s_t5.card1, s_t5.card2, 1U, s_t5.mission_ticks);
			}
			break;
		}

		case T5S_START_PICK_HOLD:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_MAG_HOLD_TICKS)
			{
				T5Track_Reset();
				T5Track_SetBias(T5_TRACK_BIAS_CENTER);
				T5_SetTrackingSpeed(0);
				T5_EnterState(T5S_LEG1_TO_TMAIN, 1U);
			}
			break;
		}
#endif

		/* =================================================================
		 * LEG 1: Start S -> T_main -> 90-deg Turn onto Spine
		 * ================================================================= */
		case T5S_LEG1_TO_TMAIN:
		{
			/* Start S bar clear guard: when car starts with Front 8-IR sitting ON Start S bar,
			 * drive straight out cleanly with anti-stiction launch boost (never stalls waiting for push!).
			 */
			if ((s_t5.state_ticks <= T5_START_BAR_CLEAR_TICKS) && (f_cnt >= 4U))
			{
				int16_t lp = 58, rp = 58;
				T5_ApplyLaunchBoost(&lp, &rp, s_t5.state_ticks, T5_LAUNCH_MIN_PWM, T5_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);
				break;
			}

			/* Strict T_main guard: NEVER lock straight or false-trigger on an S-curve! */
			{
				uint8_t tmain_cand = ((f_cnt >= 6U) || ((f_cnt >= 5U) && ((f_mask & 0xE0U) != 0U) && ((f_mask & 0x07U) != 0U))) ? 1U : 0U;

				if ((s_t5.state_ticks >= T5_TMAIN_MIN_TICKS) && tmain_cand)
				{
					robot_set_motor(50, 50);
					s_t5.f_latch_mask |= f_mask;
					s_t5.f_latch_age = 0;

					if (s_t5.f_latch_mask == 0xFFU)
					{
						T5_EnterState(T5S_LEG1_TMAIN_NUDGE, 1U);
						break;
					}
					if (f_cnt >= T5_TMAIN_FRONT_ALL_REQ)
					{
						s_t5.debounce_cnt++;
						if (s_t5.debounce_cnt >= 3U)
						{
							T5_EnterState(T5S_LEG1_TMAIN_NUDGE, 1U);
							break;
						}
					}
				}
				else
				{
					T5TrackStatus_t st;
					int16_t lp, rp;
					if (s_t5.f_latch_mask != 0U)
					{
						s_t5.f_latch_age++;
						if ((f_cnt <= 2U) || (s_t5.f_latch_age >= 10U))
						{
							s_t5.f_latch_mask = 0;
							s_t5.debounce_cnt = 0;
						}
					}
					T5Track_UpdateWithMask(f_mask);
					st = T5Track_GetStatus();
					if (st.auto_stopped)
					{
						T5_FailWithError("LOST ON S-CURVE!");
						break;
					}
					lp = st.left_pwm;
					rp = st.right_pwm;
					T5_ApplyLaunchBoost(&lp, &rp, s_t5.state_ticks, T5_LAUNCH_MIN_PWM, T5_LAUNCH_BOOST_TICKS);
					robot_set_motor(lp, rp);
				}
			}
			break;
		}

		case T5S_LEG1_TMAIN_NUDGE:
		{
			/* Pure-straight nudge (balanced by global motor trim) so axle lands cleanly on T_main! */
			robot_set_motor(T5_STRAIGHT_PWM_L, T5_STRAIGHT_PWM_R);

			/* Self-healing T_main verification: ahead of REAL T_main is pure-white E entrance!
			 * If Front 8-IR NEVER sees white and stays on a centered narrow black line, it was
			 * a false trigger (floor crease/shadow) -> abort turn & resume S-curve tracking!
			 */
			if (s_t5.state_ticks >= 18U)
			{
				if (f_cnt == 0U)
				{
					if (s_t5.front_white_cnt < 250U) s_t5.front_white_cnt++;
				}
				else if (((f_mask & 0x3CU) != 0U) && (f_cnt <= 3U))
				{
					if (s_t5.front_line_cnt < 250U) s_t5.front_line_cnt++;
				}
			}

			if (s_t5.state_ticks >= T5_TMAIN_NUDGE_TICKS)
			{
				if ((s_t5.front_white_cnt == 0U) && (s_t5.front_line_cnt >= 15U))
				{
					T5Track_Reset();
					T5Track_SetBias(T5_TRACK_BIAS_CENTER);
					T5_SetTrackingSpeed(0U);
					T5_EnterState(T5S_LEG1_TO_TMAIN, 1U);
					s_t5.state_ticks = (T5_TMAIN_MIN_TICKS > 80U) ? (T5_TMAIN_MIN_TICKS - 80U) : 0U;
					break;
				}
				robot_set_motor(0, 0);
				T5_EnterState(T5S_LEG1_TMAIN_TURN90, 1U);
			}
			break;
		}

		case T5S_LEG1_TMAIN_TURN90:
		{
			/* Closed-loop 2-phase 90-deg turn (4WD skid-steer stall-proof & true-center X4/X5 lock!):
			 *   Phase 0 (sub_flag==0): Spin at 68 PWM until >=MIN_TICKS AND Front 8-IR sees pure white 30ms.
			 *   Phase 1 (sub_flag==1): Search at 60 PWM (auto-boosts to 68 PWM after 0.9s if low battery!)
			 *                          until true center X4/X5 (0x18) locks squarely onto the spine!
			 */
			int8_t  dir = s_t5.leg1_route.tmain_turn_dir; /* -1=LEFT, +1=RIGHT */
			int16_t pwm = ((!s_t5.sub_flag) || (s_t5.state_ticks >= T5_TURN90_BOOST_TICKS))
			              ? T5_TURN90_SPIN_PWM : T5_TURN90_SEARCH_PWM;
			uint8_t cap_mask = (s_t5.state_ticks >= T5_TURN90_BOOST_TICKS) ? 0x3CU : 0x18U;

			robot_set_motor((dir > 0) ? pwm : (-pwm), (dir > 0) ? (-pwm) : pwm);

			if (!s_t5.sub_flag)
			{
				if (s_t5.state_ticks >= T5_TURN90_MIN_TICKS)
				{
					if (f_cnt == 0U)
					{
						s_t5.debounce_cnt++;
						if (s_t5.debounce_cnt >= 3U)
						{
							s_t5.sub_flag = 1U;
							s_t5.debounce_cnt = 0;
						}
					}
					else
					{
						s_t5.debounce_cnt = 0;
					}
				}
			}
			else
			{
				if (((f_mask & cap_mask) != 0U) && (f_cnt <= 4U))
				{
					robot_set_motor(0, 0);
					T5_EnterState(T5S_LEG1_TURN90_BRAKE, 0U);
					break;
				}
			}

			if (s_t5.state_ticks >= T5_TURN90_MAX_TICKS)
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_LEG1_TURN90_BRAKE, 0U);
			}
			break;
		}

		case T5S_LEG1_TURN90_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_BRAKE_SETTLE_TICKS)
			{
				T5Track_Reset();
				T5Track_SetBias(T5_TRACK_BIAS_CENTER);
				T5_SetTrackingSpeed(1U); /* Spine speed */
				s_t5.spine_total_ticks = 0;
				T5_EnterState(T5S_SPINE_TO_YFORK, 1U);
			}
			break;
		}

		/* =================================================================
		 * SHARED NAVIGATION: Spine (Dynamic Slowdown) -> Y-Fork Verify + 60-deg Turn -> Branch
		 * ================================================================= */
		case T5S_SPINE_TO_YFORK:
		{
			if (s_t5.spine_total_ticks < 60000U)
			{
				s_t5.spine_total_ticks++;
			}
			if (f_cnt > s_t5.yfork_peak_cnt)
			{
				s_t5.yfork_peak_cnt = f_cnt;
			}

			/* Dynamic speed: brisk exit from T_main, then automatically drop to precision
			 * Y-fork approach speed after 0.35s so Y_AB/Y_CD is NEVER missed even on fast batteries!
			 */
			if (s_t5.spine_total_ticks == T5_SPINE_SLOWDOWN_TICKS)
			{
				T5_SetTrackingSpeed(2U);
			}

			/* Arm Y detection only after clearing the T-turn. A broad activation of >=5/8
			 * sensors for 20ms is the Y-junction signature; keep rolling slowly into the turn.
			 */
			if (s_t5.spine_total_ticks >= T5_SPINE_YFORK_MIN_TICKS)
			{
				if (T5_IsYForkWideActivation(f_mask, f_cnt))
				{
					robot_set_motor(T5_CRAWL_PWM_L, T5_CRAWL_PWM_R);
					s_t5.debounce_cnt++;
					if (s_t5.debounce_cnt >= T5_YFORK_DETECT_STABLE_TICKS)
					{
						Serial_SendString("[Y-DETECT] LEG=");
						Serial_SendSignedInt((int32_t)s_t5.leg_index);
						Serial_SendString(" DEST=");
						Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.active_dest));
						Serial_SendString(" (wide/split IR)\r\n");
						T5_EnterState(T5S_YFORK_NUDGE, 1U);
						break;
					}
					break;
				}
				s_t5.debounce_cnt = 0;
			}

			{
				T5TrackStatus_t st;
				int16_t lp, rp;
				T5Track_UpdateWithMask(f_mask);
				st = T5Track_GetStatus();
				if (st.auto_stopped)
				{
					T5_FailWithError("LOST ON SPINE!  ");
					break;
				}
				lp = st.left_pwm;
				rp = st.right_pwm;
				T5_ApplyLaunchBoost(&lp, &rp, s_t5.spine_total_ticks, 60, T5_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);
			}

			if (s_t5.spine_total_ticks >= T5_SPINE_YFORK_MAX_TICKS)
			{
				Serial_SendString("[Y-FAIL] peak front IR=");
				Serial_SendSignedInt((int32_t)s_t5.yfork_peak_cnt);
				Serial_SendString("/8\r\n");
				T5_FailWithError("YFORK NOT FOUND");
			}
			break;
		}

		case T5S_YFORK_NUDGE:
		{
			/* The broad activation already confirmed the Y. Crawl a calibrated short
			 * distance to place the axle at the fork, then select the branch from Card 1/2.
			 */
			robot_set_motor(T5_PARK_CRAWL_PWM_L, T5_PARK_CRAWL_PWM_R);
			if (s_t5.state_ticks >= T5_YFORK_ALIGN_TICKS)
			{
				robot_set_motor(0, 0);
				Serial_SendString("[Y-TURN] LEG=");
				Serial_SendSignedInt((int32_t)s_t5.leg_index);
				Serial_SendString(" DEST=");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.active_dest));
				Serial_SendString((T5_GetActiveYBias() == T5_TRACK_BIAS_LEFT)
				                  ? " DIR=LEFT(-1)\r\n" : " DIR=RIGHT(+1)\r\n");
				T5_EnterState(T5S_YFORK_TURN60, 1U);
			}
			break;
		}

		case T5S_YFORK_TURN60:
		{
			/* Use the route plan for both destination Y-forks: first leg uses Card 1,
			 * transfer leg uses Card 2 (B/D = LEFT, A/C = RIGHT).
			 * Uses 66->58 PWM (above 4WD skid-steer stiction, auto-boosts at 0.8s!) and true-center X4/X5 lock!
			 */
			T5TrackBias_t target_y_bias = T5_GetActiveYBias();
			int8_t  dir = (target_y_bias == T5_TRACK_BIAS_LEFT) ? (-1) : (+1);
			int16_t pwm = ((s_t5.state_ticks < T5_TURN60_SLOW_TICKS) || (s_t5.state_ticks >= T5_TURN60_BOOST_TICKS))
			              ? T5_TURN60_SPIN_PWM : T5_TURN60_SEARCH_PWM;
			uint8_t cap_mask = (s_t5.state_ticks >= T5_TURN60_BOOST_TICKS) ? 0x3CU : 0x18U;

			robot_set_motor((dir > 0) ? pwm : (-pwm), (dir > 0) ? (-pwm) : pwm);

			if ((s_t5.state_ticks >= T5_TURN60_MIN_TICKS) &&
			    ((f_mask & cap_mask) != 0U) && (f_cnt <= 4U))
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_YFORK_BRAKE, 0U);
				break;
			}

			if (s_t5.state_ticks >= T5_TURN60_MAX_TICKS)
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_YFORK_BRAKE, 0U);
			}
			break;
		}

		case T5S_YFORK_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_BRAKE_SETTLE_TICKS)
			{
				T5Track_Reset();
				T5Track_SetBias(T5_TRACK_BIAS_CENTER);
				T5_SetTrackingSpeed(3U); /* Controlled branch approach speed */
				T5_EnterState(T5S_BRANCH_TO_STOPBAR, 1U);
			}
			break;
		}

		case T5S_BRANCH_TO_STOPBAR:
		{
			uint8_t bar_cand = T5_IsFrontTransverseBar(f_mask, f_cnt);

			if ((s_t5.state_ticks >= T5_BRANCH_STOPBAR_BLANK_TICKS) && bar_cand)
			{
				uint8_t lat_span;
				robot_set_motor(T5_CRAWL_PWM_L, T5_CRAWL_PWM_R);
				s_t5.f_latch_mask |= f_mask;
				s_t5.f_latch_age = 0;
				lat_span = (((s_t5.f_latch_mask & 0xE0U) != 0U) && ((s_t5.f_latch_mask & 0x07U) != 0U)) ? 1U : 0U;

				if ((s_t5.f_latch_mask == 0xFFU) || (lat_span && (T5Track_CountBits8(s_t5.f_latch_mask) >= 6U)))
				{
					s_t5.debounce_cnt++;
					if (((s_t5.f_latch_mask == 0xFFU) && (s_t5.debounce_cnt >= 2U)) || (s_t5.debounce_cnt >= 3U))
					{
						if (s_t5.leg_index == 1U)
						{
							if (T5_SCAN_NUDGE_TICKS > 0U)
							{
								T5_EnterState(T5S_SCAN_NUDGE, 1U);
							}
							else
							{
								robot_set_motor(0, 0);
								Camera_RequestRecognize(2U, T5_CAM_TIMEOUT_TICKS);
								SignalUI_Trigger(SIG_EVT_RECOGNIZING, 0);
								T5_EnterState(T5S_SCAN_CARD2, 1U);
								SignalUI_OLED_DrawPhase(T5_ID,
								                        T5_PhaseText16(s_t5.state),
								                        s_t5.card1, s_t5.card2,
								                        Electromagnet_IsOn(), s_t5.mission_ticks);
							}
						}
						else
						{
							robot_set_motor(0, 0);
							T5_EnterState(T5S_UNLOAD_ENTRY, 1U);
						}
						break;
					}
				}
			}
			else
			{
				T5TrackStatus_t st;
				int16_t lp, rp;
				if (s_t5.f_latch_mask != 0U)
				{
					s_t5.f_latch_age++;
					if ((f_cnt <= 2U) || (s_t5.f_latch_age >= 10U))
					{
						s_t5.f_latch_mask = 0;
						s_t5.debounce_cnt = 0;
					}
				}
				T5Track_UpdateWithMask(f_mask);
				st = T5Track_GetStatus();
				if (st.auto_stopped)
				{
					T5_FailWithError("LOST ON BRANCH! ");
					break;
				}
				lp = st.left_pwm;
				rp = st.right_pwm;
				T5_ApplyLaunchBoost(&lp, &rp, s_t5.state_ticks, 58, 8U);
				robot_set_motor(lp, rp);
			}
			break;
		}

		/* Zone 2: front stop line first, then rear stop line and magnet release. */
		case T5S_UNLOAD_ENTRY:
		{
			if (s_t5.sub_flag == 0U)
			{
				/* Full 300ms dead stop on stop-bar to kill branch inertia */
				robot_set_motor(0, 0);
				if (s_t5.state_ticks >= T5_STOP_PAUSE_TICKS)
				{
					s_t5.sub_flag = 1U;
					s_t5.state_ticks = 0;
					s_t5.r_latch_mask = 0;
					s_t5.r_latch_age = 0;
					s_t5.front_white_cnt = 0;
					s_t5.front_line_cnt = 0;
				}
			}
			else if (s_t5.sub_flag == 1U)
			{
				int16_t lp = T5_STRAIGHT_PWM_L;
				int16_t rp = T5_STRAIGHT_PWM_R;

				/* Self-healing guard: past a REAL A/B/C/D stop-bar, the box floor is PURE WHITE! */
				if (f_cnt == 0U)
				{
					if (s_t5.front_white_cnt < 250U) s_t5.front_white_cnt++;
					s_t5.front_line_cnt = 0;
				}
				else if ((s_t5.state_ticks >= 30U) && (s_t5.front_white_cnt == 0U) && (f_cnt <= 3U))
				{
					s_t5.front_line_cnt++;
					if (s_t5.front_line_cnt >= 20U)
					{
						T5Track_Reset();
						T5Track_SetBias(T5_TRACK_BIAS_CENTER);
						T5_SetTrackingSpeed(3U);
						T5_EnterState(T5S_BRANCH_TO_STOPBAR, 1U);
						s_t5.state_ticks = T5_BRANCH_STOPBAR_BLANK_TICKS;
						break;
					}
				}

				/* Simultaneous pure-straight launch (globally balanced by motor trim, ZERO Rear-4 steering!) */
				T5_ApplyLaunchBoost(&lp, &rp, s_t5.state_ticks, T5_LAUNCH_MIN_PWM, T5_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);

				if ((s_t5.state_ticks >= T5_UNLOAD_REAR_MIN_TICKS) && T5_CheckRearStopBar(r_mask, r_cnt))
				{
#if (T5_POST_REAR_TICKS == 0U)
					robot_set_motor(0, 0);
					T5_EnterState(T5S_UNLOAD_BRAKE_DROP, 1U);
#else
					s_t5.sub_flag = 2U;
					s_t5.state_ticks = 0;
#endif
					break;
				}

				if (s_t5.state_ticks >= T5_UNLOAD_TIMEOUT_TICKS)
				{
					robot_set_motor(0, 0);
					T5_FailWithError("DEST REAR BAR!  ");
				}
			}
#if (T5_POST_REAR_TICKS > 0U)
			else
			{
				robot_set_motor(T5_STRAIGHT_PWM_L, T5_STRAIGHT_PWM_R);
				if (s_t5.state_ticks >= T5_POST_REAR_TICKS)
				{
					robot_set_motor(0, 0);
					T5_EnterState(T5S_UNLOAD_BRAKE_DROP, 1U);
				}
			}
#endif
			break;
		}

		case T5S_UNLOAD_BRAKE_DROP:
		{
			robot_set_motor(0, 0);
			/* Wait 200ms dead-still before cutting magnet so iron plate drops straight without sliding */
			if (s_t5.state_ticks >= T5_BRAKE_SETTLE_TICKS)
			{
				Electromagnet_OFF();
				SignalUI_Trigger(SIG_EVT_MAG_DROP, 0);
				T5_EnterState(T5S_UNLOAD_SETTLE, 1U);
				SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
				                        s_t5.card1, s_t5.card2, 0U, s_t5.mission_ticks);
			}
			break;
		}

		case T5S_UNLOAD_SETTLE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_DROP_SETTLE_TICKS)
			{
				if (T5_DROP_BACKOFF_TICKS > 0U)
				{
					T5_EnterState(T5S_UNLOAD_BACKOFF, 1U);
				}
				else
				{
					T5_FinishSuccess(Camera_LetterToChar(s_t5.active_dest));
				}
			}
			break;
		}

		case T5S_UNLOAD_BACKOFF:
		{
#if (T5_DROP_BACKOFF_TICKS > 0U)
			robot_set_motor(-T5_CRAWL_PWM_L, -T5_CRAWL_PWM_R);
			if (s_t5.state_ticks >= T5_DROP_BACKOFF_TICKS)
			{
				T5_FinishSuccess(Camera_LetterToChar(s_t5.active_dest));
			}
#else
			T5_FinishSuccess(Camera_LetterToChar(s_t5.active_dest));
#endif
			break;
		}

		/* =================================================================
		 * TASK 5 (ADV 2) ZONE 1: SCAN CARD 2 -> (OPT DROP 1) -> PICK CARD 2
		 * ================================================================= */
		case T5S_SCAN_NUDGE:
		{
#if (T5_SCAN_NUDGE_TICKS > 0U)
			robot_set_motor(T5_CRAWL_PWM_L, T5_CRAWL_PWM_R);
			if (s_t5.state_ticks >= T5_SCAN_NUDGE_TICKS)
#endif
			{
				robot_set_motor(0, 0);
				Camera_RequestRecognize(2U, T5_CAM_TIMEOUT_TICKS);
				SignalUI_Trigger(SIG_EVT_RECOGNIZING, 0);
				T5_EnterState(T5S_SCAN_CARD2, 1U);
				SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
				                        s_t5.card1, s_t5.card2,
				                        Electromagnet_IsOn(), s_t5.mission_ticks);
			}
			break;
		}

		case T5S_SCAN_CARD2:
		{
			CamState_t cs = Camera_GetState();
			robot_set_motor(0, 0);

			if (cs == CAM_ST_READY)
			{
				CamLetter_t cand = Camera_GetResult();
				uint8_t pair_ok;
#if (T5_ALLOW_ADJACENT == 1)
				pair_ok = (cand != CAM_LETTER_NONE && cand != s_t5.card1) ? 1U : 0U;
#else
				pair_ok = T5_IsNonAdjacentPair(s_t5.card1, cand);
#endif
				if (!pair_ok)
				{
					/* Non-adjacent sanity guard: reject same/adjacent misread & rescan! */
					s_t5.scan_retry_cnt++;
					Serial_SendString("[WARN] Card2=");
					Serial_SendByte((uint8_t)Camera_LetterToChar(cand));
					Serial_SendString(" invalid/adjacent to Card1=");
					Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card1));
					Serial_SendString(", rescanning...\r\n");

					if (s_t5.scan_retry_cnt >= 3U)
					{
						T5_FailWithError("CARD2 ADJ/BAD!  ");
					}
					else
					{
						Camera_RequestRecognize(2U, 600U);
					}
					break;
				}

				s_t5.card2 = cand;
				s_t5.active_dest = cand;
				SignalUI_TriggerLetter(s_t5.card2);
				SignalUI_OLED_DrawLetterBanner(2U, s_t5.card2, s_t5.mission_ticks);

				Serial_SendString(">>> CARD 2 RECOGNIZED: ");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card2));
				Serial_SendString(" <<<\r\n");

				T5_EnterState(T5S_SHOW_CARD2, 0U);
			}
			else if (cs == CAM_ST_TIMEOUT)
			{
				T5_FailWithError("CAM2 TIMEOUT!   ");
			}
			break;
		}

		case T5S_SHOW_CARD2:
		{
			robot_set_motor(0, 0);
			if ((s_t5.state_ticks >= T5_LETTER_ANNOUNCE_MIN_TICKS) && (!SignalUI_IsPatternBusy()))
			{
				if (!T5_PlanTransfer(s_t5.card1, s_t5.card2, &s_t5.leg2_route))
				{
					T5_FailWithError("BAD LEG2 PLAN!  ");
					break;
				}

				Serial_SendString("[PLAN LEG2] ");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card1));
				Serial_SendString("->");
				Serial_SendByte((uint8_t)Camera_LetterToChar(s_t5.card2));
#if (T5_TURN_MODE == T5_TURN_SIBLING_KTURN)
				if (!s_t5.leg2_route.is_adjacent)
				{
					Serial_SendString(" | RevTail=");
					Serial_SendString((s_t5.leg2_route.kturn_rev_bias == T5_REAR4_BIAS_LEFT) ? "LEFT" : "RIGHT");
				}
				else
#endif
				{
					Serial_SendString(" | Spin120=");
					Serial_SendString((s_t5.leg2_route.yfork_spin120_dir > 0) ? "RIGHT" : "LEFT");
				}
				Serial_SendString(" | CrossTm=");
				Serial_SendString((s_t5.leg2_route.cross_tmain_bias == T5_TRACK_BIAS_LEFT) ? "LEFT" : "RIGHT");
				Serial_SendString(" | DestY=");
				Serial_SendString((s_t5.leg2_route.dest_yfork_bias == T5_TRACK_BIAS_LEFT) ? "LEFT\r\n" : "RIGHT\r\n");

#if (T5_CARRY_FIRST_PLATE == 1)
				/* Optional dual-plate mode: advance slightly to unload Plate 1 BEFORE picking Card 2 */
				T5_EnterState(T5S_DROP1_ADV, 1U);
#else
				/* Official PDF mode (empty Leg 1): energize magnet FIRST, then sweep over Card 2! */
				T5_EnterState(T5S_PICK2_MAG_ON, 1U);
#endif
				SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
				                        s_t5.card1, s_t5.card2,
				                        Electromagnet_IsOn(), s_t5.mission_ticks);
			}
			break;
		}

#if (T5_CARRY_FIRST_PLATE == 1)
		case T5S_DROP1_ADV:
		{
			robot_set_motor(T5_CRAWL_PWM_L, T5_CRAWL_PWM_R);
			if (s_t5.state_ticks >= T5_DROP1_ADV_TICKS)
			{
				robot_set_motor(0, 0);
				Electromagnet_OFF();
				SignalUI_Trigger(SIG_EVT_MAG_DROP, 0);
				T5_EnterState(T5S_DROP1_SETTLE, 1U);
			}
			break;
		}

		case T5S_DROP1_SETTLE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_DROP_SETTLE_TICKS)
			{
				T5_EnterState(T5S_PICK2_MAG_ON, 1U);
			}
			break;
		}
#endif

		case T5S_PICK2_MAG_ON:
		{
			/* Energize electromagnet while stationary (staggered power + full magnetic flux)
			 * BEFORE rolling forward to sweep Card 2 (placed +5cm past bar, 12cm ahead of magnet)!
			 */
			robot_set_motor(0, 0);
			if (s_t5.state_ticks == 1U)
			{
				Electromagnet_ON();
				SignalUI_Trigger(SIG_EVT_MAG_PICK, 0);
				SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
				                        s_t5.card1, s_t5.card2, 1U, s_t5.mission_ticks);
			}
			if (s_t5.state_ticks >= T5_PICK2_MAG_PRE_TICKS)
			{
				T5_EnterState(T5S_PICK2_SWEEP, 1U);
			}
			break;
		}

		case T5S_PICK2_SWEEP:
		{
			uint8_t pwm = (s_t5.state_ticks <= T5_LAUNCH_BOOST_TICKS)
			              ? T5_LAUNCH_MIN_PWM : T5_PICK2_SWEEP_PWM;

			/* Latch the rear bar before issuing another forward command. */
			if ((s_t5.state_ticks >= T5_PICK2_SWEEP_MIN_TICKS) &&
			    T5_CheckRearStopBar(r_mask, r_cnt))
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_PICK2_HOLD, 1U);
				break;
			}
			if (s_t5.state_ticks >= T5_PICK2_SWEEP_MAX_TICKS)
			{
				T5_FailWithError("Z1 REAR BAR!   ");
				break;
			}

			/* Raw forward channels bypass robot_set_motor's global wheel trim
			 * only for the pickup sweep. Both motors use the same duty cycle.
			 */
			robot_speed(pwm, 0U, pwm, 0U);
			break;
		}

		case T5S_PICK2_HOLD:
		{
			if (s_t5.state_ticks < T5_PICK2_HOLD_TICKS)
			{
				robot_set_motor(0, 0);
				break;
			}

			/* Start reversing even when Rear-4 is still on the pickup bar.
			 * REV_Y checks for bar clearance only after the car is moving.
			 */
			s_t5.leg_index = 2U;
			T5Rear_Reset();
			T5Rear_SetBias(T5_REAR4_BIAS_CENTER);
#if (T5_TURN_MODE == T5_TURN_SIBLING_KTURN)
#if (T5_ALLOW_ADJACENT == 1)
			if (!s_t5.leg2_route.is_adjacent)
#endif
			{
				robot_set_motor(-T5_LAUNCH_MIN_PWM, -T5_LAUNCH_MIN_PWM);
				T5_EnterState(T5S_KTURN_REV_Y, 1U);
				break;
			}
#endif
#if T5_USE_SPIN
			T5_EnterState(T5S_REV_TO_YFORK, 1U);
			break;
#endif
		}

#if T5_USE_SPIN
		/* =================================================================
		 * TASK 5 LEG 2: 4-IR Reverse to Y-Fork -> 120-deg Closed-Loop Spin
		 *               -> Cross T_main (Biased) -> Dest Y-Fork -> Unload!
		 * ================================================================= */
		case T5S_REV_TO_YFORK:
		{
			if ((s_t5.state_ticks < T5_REV_BAR_BLANK_TICKS) &&
			    ((r_cnt == 0U) || (r_cnt >= 3U)))
			{
				robot_set_motor(-T5_CRAWL_PWM_L, -T5_CRAWL_PWM_R);
			}
			else
			{
				T5Rear_UpdateEx(0U);
			}

			/* After clearing the 30cm stem min time, detect Y-fork widening (0111/1111/1001) */
			if (s_t5.state_ticks >= T5_REV_YFORK_MIN_TICKS)
			{
				if ((r_cnt >= 3U) || (r_mask == 0x09U))
				{
					s_t5.debounce_cnt++;
					if (s_t5.debounce_cnt >= 2U)
					{
						T5_EnterState(T5S_REV_CENTER_Y, 1U);
						break;
					}
				}
				else
				{
					s_t5.debounce_cnt = 0;
				}
			}

			if (s_t5.state_ticks >= T5_REV_YFORK_MAX_TICKS)
			{
				T5_EnterState(T5S_REV_CENTER_Y, 1U);
			}
			break;
		}

		case T5S_REV_CENTER_Y:
		{
			/* Reverse extra ~9-10cm so car rotation center sits dead-on Y_AB / Y_CD (max clearance!) */
			robot_set_motor(-T5_CRAWL_PWM_L, -T5_CRAWL_PWM_R);
			if (s_t5.state_ticks >= T5_YFORK_CENTER_TICKS)
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_REV_BRAKE, 0U);
			}
			break;
		}

		case T5S_REV_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_BRAKE_SETTLE_TICKS)
			{
				T5_EnterState(T5S_SPIN120, 1U);
			}
			break;
		}

		case T5S_SPIN120:
		{
			/* Closed-loop 2-phase 120-deg Y-fork turn onto the main spine:
			 *   All 4 exits (A CW, B CCW, C CW, D CCW) sweep across an empty white sector
			 *   directly onto the main spine with ZERO intermediate black lines!
			 *   Phase 0 (sub_flag==0): Spin until >=MIN_TICKS AND Front 8-IR sees all-white 30ms.
			 *   Phase 1 (sub_flag==1): Slow search spin until center X3..X6 locks onto the spine!
			 */
			int8_t dir = s_t5.leg2_route.yfork_spin120_dir; /* +1=CW Right, -1=CCW Left */
			int16_t pwm = s_t5.sub_flag ? T5_SPIN120_SEARCH_PWM : T5_SPIN120_PWM;

			robot_set_motor((dir > 0) ? pwm : (-pwm), (dir > 0) ? (-pwm) : pwm);

			if (!s_t5.sub_flag)
			{
				if (s_t5.state_ticks >= T5_SPIN120_MIN_TICKS)
				{
					if (f_cnt == 0U)
					{
						s_t5.debounce_cnt++;
						if (s_t5.debounce_cnt >= 3U)
						{
							s_t5.sub_flag = 1U;
							s_t5.debounce_cnt = 0;
						}
					}
					else
					{
						s_t5.debounce_cnt = 0;
					}
				}
			}
			else
			{
				if (((f_mask & 0x3CU) != 0U) && (f_cnt <= 4U))
				{
					robot_set_motor(0, 0);
					T5_EnterState(T5S_SPIN120_BRAKE, 0U);
					break;
				}
			}

			if (s_t5.state_ticks >= T5_SPIN120_MAX_TICKS)
			{
				robot_set_motor(0, 0);
				T5_EnterState(T5S_SPIN120_BRAKE, 0U);
			}
			break;
		}

		case T5S_SPIN120_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_BRAKE_SETTLE_TICKS)
			{
				T5Track_Reset();
				if (s_t5.leg2_route.is_adjacent)
				{
					T5Track_SetBias(T5_TRACK_BIAS_CENTER);
					T5_SetTrackingSpeed(3U);
					T5_EnterState(T5S_BRANCH_TO_STOPBAR, 1U);
				}
				else
				{
					T5Track_SetBias(s_t5.leg2_route.cross_tmain_bias);
					T5_SetTrackingSpeed(5U);
					T5_EnterState(T5S_CROSS_TMAIN, 1U);
				}
			}
			break;
		}

#endif

		/* Task 5: the first widening selects the sibling. Only a later full
		 * activation after a turn and a separate stretch of line can stop us.
		 */
		case T5S_KTURN_REV_Y:
		{
			/* Require the pickup bar to clear, including a possible white gap
			 * between X2 and X3. Elapsed time alone cannot advance the route.
			 */
			if (!s_t5.sub_flag && (s_t5.state_ticks >= T5_KTURN_REV_BAR_BLANK_TICKS))
			{
				if (r_cnt <= 2U)
				{
					if (++s_t5.debounce_cnt >= T5_KTURN_REV_CLEAR_TICKS)
					{
						s_t5.sub_flag = 1U;
					}
				}
				else
				{
					s_t5.debounce_cnt = 0;
				}
			}

			if (s_t5.sub_flag && (s_t5.state_ticks >= T5_KTURN_REV_YFORK_MIN_TICKS) &&
			    (r_cnt >= 3U))
			{
				T5_DriveSiblingTurn();
				T5Rear_Reset();
				T5_EnterState(T5S_KTURN_REV_TURN, 1U);
				break;
			}
			if (s_t5.state_ticks >= T5_KTURN_REV_YFORK_MAX_TICKS)
			{
				T5_FailWithError("REV Y NOT FOUND ");
				break;
			}

			/* The first launch interval started at the end of PICK2_HOLD. */
			if (s_t5.state_ticks < T5_LAUNCH_BOOST_TICKS)
			{
				robot_set_motor(-T5_LAUNCH_MIN_PWM, -T5_LAUNCH_MIN_PWM);
			}
			else if ((s_t5.state_ticks < T5_KTURN_REV_BAR_BLANK_TICKS) &&
			         ((r_cnt == 0U) || (r_cnt >= 3U)))
			{
				robot_set_motor(-T5_REAR4_BASE_SPEED, -T5_REAR4_BASE_SPEED);
			}
			else
			{
				T5Rear_UpdateEx(0U);
			}
			break;
		}

		case T5S_KTURN_REV_TURN:
		{
			/* Hold the arc through the fork. A contiguous narrow line can guide
			 * the final correction, but only the center probes can confirm lock.
			 */
			uint8_t narrow = (r_cnt == 1U) || (r_mask == 0x0CU) ||
			                 (r_mask == 0x06U) || (r_mask == 0x03U);
			if ((s_t5.state_ticks < T5_KTURN_REV_TURN_MIN_TICKS) || !narrow)
			{
				s_t5.debounce_cnt = 0;
				T5_DriveSiblingTurn();
			}
			else
			{
				T5Rear_UpdateEx(0U);
				if (T5_RearCenterLine(r_mask))
				{
					if (++s_t5.debounce_cnt >= T5_KTURN_REV_LOCK_TICKS)
					{
						T5_EnterState(T5S_KTURN_REV_BAR, 1U);
						break;
					}
				}
				else
				{
					s_t5.debounce_cnt = 0;
				}
			}
			if (s_t5.state_ticks >= T5_KTURN_REV_TURN_MAX_TICKS)
			{
				T5_FailWithError("REV Y NO LOCK!  ");
			}
			break;
		}

		case T5S_KTURN_REV_BAR:
		{
			if (s_t5.sub_flag && (r_cnt > s_t5.sib_peak_cnt))
			{
				s_t5.sib_peak_cnt = r_cnt;
			}

			/* A wide patch that persists across the guard interval cannot arm
			 * the stop. First observe the sibling line beyond the guard.
			 */
			if (!s_t5.sub_flag)
			{
				if ((s_t5.state_ticks >= T5_KTURN_SIB_BAR_BLANK_TICKS) &&
				    T5_RearCenterLine(r_mask))
				{
					s_t5.sub_flag = 1U;
					Serial_SendString("[KTURN] SIB BAR ARMED\r\n");
				}
			}
			else if (r_mask == 0x0FU)
			{
				if (++s_t5.debounce_cnt >= 2U)
				{
					robot_set_motor(0, 0);
					T5_EnterState(T5S_KTURN_BRAKE, 1U);
					break;
				}
			}
			else
			{
				s_t5.debounce_cnt = 0;
			}

			if (s_t5.state_ticks >= T5_KTURN_SIB_BAR_MAX_TICKS)
			{
				/* Report why the bar was missed before resetting the state counters. */
				if (T5Rear_GetStatus().action == T5_REAR4_ACT_LOST_STOP)
				{
					T5_FailWithError("SIB LINE LOST!  ");
				}
				else if (!s_t5.sub_flag)
				{
					T5_FailWithError("SIB NO CENTER!  ");
				}
				else if (s_t5.sib_peak_cnt == 4U)
				{
					T5_FailWithError("SIB BAR BRIEF!  ");
				}
				else
				{
					static char reason[] = "SIB BAR MAX 0/4 ";
					reason[12] = (char)('0' + s_t5.sib_peak_cnt);
					T5_FailWithError(reason);
				}
				break;
			}
			T5Rear_UpdateEx(0U);
			break;
		}

		case T5S_KTURN_BRAKE:
		{
			robot_set_motor(0, 0);
			if (s_t5.state_ticks >= T5_KTURN_SIB_BRAKE_TICKS)
			{
				T5Track_Reset();
				T5Track_SetBias(s_t5.leg2_route.kturn_exit_y_bias);
				T5_SetTrackingSpeed(4U); /* Smooth 60-deg K-turn exit speed (44/35) */
				T5_EnterState(T5S_KTURN_EXIT_Y, 1U);
			}
			break;
		}

		case T5S_KTURN_EXIT_Y:
		{
			{
				T5TrackStatus_t st;
				int16_t lp, rp;
				T5Track_UpdateWithMask(f_mask);
				st = T5Track_GetStatus();
				lp = st.left_pwm;
				rp = st.right_pwm;
				T5_ApplyLaunchBoost(&lp, &rp, s_t5.state_ticks, 60, T5_LAUNCH_BOOST_TICKS);
				robot_set_motor(lp, rp);
			}

			if (s_t5.state_ticks >= T5_KTURN_EXIT_Y_MIN_TICKS)
			{
				if (T5_IsYForkWideActivation(f_mask, f_cnt))
				{
					s_t5.yfork_clear_cnt = 0;
					s_t5.debounce_cnt++;
					if (s_t5.debounce_cnt >= T5_YFORK_DETECT_STABLE_TICKS)
					{
						s_t5.yfork_seen = 1U;
					}
				}
				else if (s_t5.yfork_seen && (f_cnt >= 1U) && (f_cnt <= 3U))
				{
					s_t5.yfork_clear_cnt++;
					if (s_t5.yfork_clear_cnt >= 6U)
					{
						T5Track_SetBias(s_t5.leg2_route.cross_tmain_bias);
						T5_SetTrackingSpeed(5U); /* Brisk T_main crossing (48/38) */
						T5_EnterState(T5S_CROSS_TMAIN, 1U);
						break;
					}
				}
				else if (!s_t5.yfork_seen)
				{
					s_t5.debounce_cnt = 0;
				}
				else
				{
					s_t5.yfork_clear_cnt = 0;
				}
			}

			if (s_t5.state_ticks >= T5_KTURN_EXIT_Y_MAX_TICKS)
			{
				T5_FailWithError("EXIT Y NOT FOUND");
			}
			break;
		}

		case T5S_CROSS_TMAIN:
		{
			T5Track_UpdateWithMask(f_mask);

			if (s_t5.state_ticks >= T5_CROSS_TMAIN_MIN_TICKS)
			{
				uint8_t side_bits = s_t5.leg2_route.tmain_side_is_right
				                    ? (uint8_t)(f_mask & 0x07U)
				                    : (uint8_t)(f_mask & 0xE0U);

				if ((f_cnt >= 4U) && (T5Track_CountBits8(side_bits) >= 2U))
				{
					s_t5.sub_flag = 1U;
					s_t5.debounce_cnt = 0;
				}
				else if (s_t5.sub_flag && (f_cnt >= 1U) && (f_cnt <= 3U))
				{
					s_t5.debounce_cnt++;
					if (s_t5.debounce_cnt >= 4U)
					{
						Serial_SendString("[LEG2] T_main cleared; start destination-Y search\r\n");
						T5Track_SetBias(T5_TRACK_BIAS_CENTER);
						T5_SetTrackingSpeed(1U); /* Brisk spine -> drops to 46/36 at 35 ticks for dest Y-fork! */
						s_t5.spine_total_ticks = 0;
						T5_EnterState(T5S_SPINE_TO_YFORK, 1U);
						break;
					}
				}
			}

			if (s_t5.state_ticks >= T5_CROSS_TMAIN_MAX_TICKS)
			{
				Serial_SendString("[LEG2] T_main sensor signature timed out; start destination-Y search\r\n");
				T5Track_SetBias(T5_TRACK_BIAS_CENTER);
				T5_SetTrackingSpeed(1U);
				s_t5.spine_total_ticks = 0;
				T5_EnterState(T5S_SPINE_TO_YFORK, 1U);
			}
			break;
		}

		default:
			T5_FailWithError("T5 STATE ERROR! ");
			break;
	}
}

Task5Result_t Task5_Tick10ms(void)
{
	T5_Step10ms();
	if (s_t5.state == T5S_DONE) return TASK5_DONE;
	if (s_t5.state == T5S_ERROR) return TASK5_ERROR;

	/* Refresh the clock only while stationary for a camera request. */
	if ((s_t5.state == T5S_SCAN_CARD1) || (s_t5.state == T5S_SCAN_CARD2))
	{
		if (++s_t5.scan_ui_ticks >= 50U)
		{
			s_t5.scan_ui_ticks = 0U;
			SignalUI_OLED_DrawPhase(T5_ID, T5_PhaseText16(s_t5.state),
			                        s_t5.card1, s_t5.card2,
			                        Electromagnet_IsOn(), s_t5.mission_ticks);
		}
	}
	else
	{
		s_t5.scan_ui_ticks = 0U;
	}
	return TASK5_RUNNING;
}
