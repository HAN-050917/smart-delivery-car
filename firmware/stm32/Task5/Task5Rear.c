#include "Task5Rear.h"
#include "robot.h"

/* Limit size optimization to this controller on Keil ARMCC 5. */
#if defined(__CC_ARM)
#pragma O2
#endif

/* Symmetric weights from Car REAR-LEFT (bit3) to Car REAR-RIGHT (bit0) */
static const int8_t s_rear4_weights[4] = { -3, -1, 1, 3 };

static uint8_t       s_black_level = T5_IR4_BLACK_LEVEL_DEFAULT;
static uint8_t       s_reverse_order = T5_IR4_REVERSE_ORDER_DEFAULT;
static float         s_prev_err = 0.0f;
static float         s_filt_d = 0.0f;
static float         s_last_valid_err = 0.0f;
static uint8_t       s_first_tick = 1;
static uint16_t      s_run_ticks = 0;
static uint16_t      s_lost_ticks = 0;
static T5RearBias_t   s_bias = T5_REAR4_BIAS_CENTER;
static T5RearStatus_t s_st;

/* Preserve ordinary centered/near-centered line masks during reverse tracking.
 * Apply branch bias to wide or outer-only signatures so the center pair guides the tail
 * between forks and branch entry remains decisive at the Y split.
 */
static uint8_t rear4_apply_bias_filter(uint8_t mask4, T5RearBias_t bias)
{
	uint8_t i;
	uint8_t cnt = T5Ir4_CountBits(mask4);

	if ((bias == T5_REAR4_BIAS_CENTER) || (mask4 == 0U))
	{
		return mask4;
	}
	/* One or two active probes that include the center pair are normal tracking data.
	 * Keep their weighted centroid instead of forcing the far edge and causing sway.
	 */
	if ((cnt <= 2U) && ((mask4 & 0x06U) != 0U))
	{
		return mask4;
	}
	if (bias == T5_REAR4_BIAS_LEFT)
	{
		for (i = 0; i < 4U; i++)
		{
			uint8_t b = (uint8_t)(1U << (3U - i));
			if ((mask4 & b) != 0U)
			{
				return b;
			}
		}
	}
	else /* T5_REAR4_BIAS_RIGHT */
	{
		for (i = 0; i < 4U; i++)
		{
			uint8_t b = (uint8_t)(1U << i);
			if ((mask4 & b) != 0U)
			{
				return b;
			}
		}
	}
	return mask4;
}

static float rear4_abs_f(float x)
{
	return (x < 0.0f) ? (-x) : x;
}

void T5Rear_SetBias(T5RearBias_t bias)
{
	s_bias = bias;
}

uint8_t T5Ir4_ReadRawMask(void)
{
	uint8_t x1 = (GPIO_ReadInputDataBit(T5_IR4_X1_PORT, T5_IR4_X1_PIN) == Bit_SET) ? 1U : 0U; /* PA15 */
	uint8_t x2 = (GPIO_ReadInputDataBit(T5_IR4_X2_PORT, T5_IR4_X2_PIN) == Bit_SET) ? 1U : 0U; /* PB3  */
	uint8_t x3 = (GPIO_ReadInputDataBit(T5_IR4_X3_PORT, T5_IR4_X3_PIN) == Bit_SET) ? 1U : 0U; /* PB4  */
	uint8_t x4 = (GPIO_ReadInputDataBit(T5_IR4_X4_PORT, T5_IR4_X4_PIN) == Bit_SET) ? 1U : 0U; /* PB5  */

	return (uint8_t)((x1 << 3) | (x2 << 2) | (x3 << 1) | x4);
}

uint8_t T5Ir4_ReadLineMask(void)
{
	uint8_t raw = T5Ir4_ReadRawMask();
	uint8_t line_mask = 0;
	uint8_t i;

	for (i = 0; i < 4; i++)
	{
		/* i=0 -> bit3 (X1/PA15) .. i=3 -> bit0 (X4/PB5) */
		uint8_t raw_bit = (uint8_t)((raw >> (3U - i)) & 0x01U);
		if (raw_bit == s_black_level)
		{
			if (s_reverse_order == 0U)
			{
				line_mask |= (uint8_t)(1U << (3U - i));
			}
			else
			{
				line_mask |= (uint8_t)(1U << i);
			}
		}
	}

	return line_mask;
}

uint8_t T5Ir4_CountBits(uint8_t mask4)
{
	uint8_t cnt = 0;
	uint8_t i;
	for (i = 0; i < 4; i++)
	{
		if ((mask4 >> i) & 0x01U)
		{
			cnt++;
		}
	}
	return cnt;
}

uint8_t T5Ir4_IsStopBar(uint8_t line_mask4)
{
	uint8_t cnt = T5Ir4_CountBits(line_mask4);
	uint8_t outer_l = (uint8_t)((line_mask4 >> 3) & 0x01U);
	uint8_t outer_r = (uint8_t)(line_mask4 & 0x01U);

	if (cnt == 4U)
	{
		return 1U;
	}
	if ((cnt >= 3U) && (outer_l != 0U) && (outer_r != 0U))
	{
		return 1U;
	}
	return 0U;
}

void T5Rear_Reset(void)
{
	s_prev_err = 0.0f;
	s_filt_d = 0.0f;
	s_last_valid_err = 0.0f;
	s_first_tick = 1;
	s_run_ticks = 0;
	s_lost_ticks = 0;

	s_st.raw_mask = T5Ir4_ReadRawMask();
	s_st.line_mask = T5Ir4_ReadLineMask();
	s_st.active_cnt = T5Ir4_CountBits(s_st.line_mask);
	s_st.error = 0.0f;
	s_st.left_pwm = 0;
	s_st.right_pwm = 0;
	s_st.action = T5_REAR4_ACT_IDLE;
}

void T5Rear_UpdateEx(uint8_t allow_stop_bar_brake)
{
	uint8_t raw_mask = T5Ir4_ReadRawMask();
	uint8_t line_mask = T5Ir4_ReadLineMask();
	uint8_t eff_mask = rear4_apply_bias_filter(line_mask, s_bias);
	uint8_t cnt = 0;
	int16_t w_sum = 0;
	uint8_t i;

	float err = 0.0f;
	float kp_eff;
	float raw_d;
	float turn;
	int16_t base_rev;
	int16_t left_pwm;
	int16_t right_pwm;

	s_st.raw_mask = raw_mask;
	s_st.line_mask = line_mask;

	for (i = 0; i < 4; i++)
	{
		if ((eff_mask >> (3U - i)) & 0x01U)
		{
			cnt++;
			w_sum += s_rear4_weights[i];
		}
	}
	s_st.active_cnt = T5Ir4_CountBits(line_mask);

	if (s_run_ticks < 60000U)
	{
		s_run_ticks++;
	}

	/* 1. Transverse stop bar (only when in CENTER mode; biased Y-fork mode ignores stop-bar) */
	if ((s_bias == T5_REAR4_BIAS_CENTER) && T5Ir4_IsStopBar(line_mask))
	{
		if (allow_stop_bar_brake)
		{
			s_lost_ticks = 0;
			s_prev_err = 0.0f;
			s_filt_d = 0.0f;
			s_first_tick = 1;
			s_st.error = 0.0f;
			s_st.left_pwm = 0;
			s_st.right_pwm = 0;
			s_st.action = T5_REAR4_ACT_STOP_BAR;
			robot_set_motor(0, 0);
			return;
		}
		/* When mission controller wants to drive straight across a bar/fork: go straight reverse */
		s_lost_ticks = 0;
		err = 0.0f;
	}
	/* 2. Normal 1~3 sensor weighted centroid (or biased 1-bit branch selection) */
	else if (cnt > 0U)
	{
		s_lost_ticks = 0;
		err = (float)w_sum / (float)cnt;
		s_last_valid_err = err;
	}
	/* 3. All white (0000): center-gap safe (NEVER violently counter-spin on X2/X3 white gap!) */
	else
	{
		if (s_lost_ticks < 60000U)
		{
			s_lost_ticks++;
		}
		if (rear4_abs_f(s_last_valid_err) < 1.5f)
		{
			/* Centered black tape sits in white gap between X2 & X3 -> keep reversing straight!
			 * Only if continuously all-white >= 250ms in biased Y-fork mode, gently steer toward bias.
			 */
			if ((s_bias != T5_REAR4_BIAS_CENTER) && (s_lost_ticks >= 25U))
			{
				err = (s_bias == T5_REAR4_BIAS_LEFT) ? (-2.2f) : 2.2f;
			}
			else
			{
				err = 0.0f;
			}
		}
		else
		{
#if (T5_REAR4_LOST_STOP_TICKS > 0U)
			if ((s_bias == T5_REAR4_BIAS_CENTER) && (s_lost_ticks >= T5_REAR4_LOST_STOP_TICKS))
			{
				s_st.error = s_last_valid_err;
				s_st.left_pwm = 0;
				s_st.right_pwm = 0;
				s_st.action = T5_REAR4_ACT_LOST_STOP;
				robot_set_motor(0, 0);
				return;
			}
#endif
			/* Line genuinely exited an outer sensor -> always recover BACK toward last_valid_err! */
			err = (s_last_valid_err < 0.0f) ? (-T5_REAR4_LOST_ERR) : T5_REAR4_LOST_ERR;
		}
	}

	/* Filtered PD controller (10ms fixed sample rate) */
	if (s_first_tick)
	{
		s_first_tick = 0;
		raw_d = 0.0f;
		s_filt_d = 0.0f;
	}
	else
	{
		raw_d = err - s_prev_err;
		s_filt_d = 0.5f * s_filt_d + 0.5f * raw_d;
	}
	s_prev_err = err;

	kp_eff = (rear4_abs_f(err) <= 1.01f) ? T5_REAR4_PID_KP_CENTER : T5_REAR4_PID_KP;
	turn = (kp_eff * err) + (T5_REAR4_PID_KD * s_filt_d);
	if (turn > T5_REAR4_TURN_MAX)  turn = T5_REAR4_TURN_MAX;
	if (turn < -T5_REAR4_TURN_MAX) turn = -T5_REAR4_TURN_MAX;

	if (s_bias != T5_REAR4_BIAS_CENTER)
	{
		/* Slower reverse while bias selects the sibling branch; steering gains stay responsive. */
		base_rev = (rear4_abs_f(err) >= 2.5f)
		           ? (int16_t)(-T5_REAR4_BIAS_CORNER_SPEED)
		           : (int16_t)(-T5_REAR4_BIAS_BASE_SPEED);
	}
	else
	{
		base_rev = (rear4_abs_f(err) >= 2.5f) ? (-T5_REAR4_CORNER_SPEED) : (-T5_REAR4_BASE_SPEED);
	}

	/* Reverse differential kinematics:
	 *   err < 0 (line on Car-LEFT)  -> turn < 0 -> Left slower reverse (base - turn), Right faster reverse (base + turn)
	 *                                              => tail swings LEFT onto the black line!
	 *   err > 0 (line on Car-RIGHT) -> turn > 0 -> Left faster reverse (base - turn), Right slower reverse (base + turn)
	 *                                              => tail swings RIGHT onto the black line!
	 */
	left_pwm  = base_rev - (int16_t)turn;
	right_pwm = base_rev + (int16_t)turn;

	if (left_pwm > T5_REAR4_MAX_PWM)   left_pwm = T5_REAR4_MAX_PWM;
	if (left_pwm < -T5_REAR4_MAX_PWM)  left_pwm = -T5_REAR4_MAX_PWM;
	if (right_pwm > T5_REAR4_MAX_PWM)  right_pwm = T5_REAR4_MAX_PWM;
	if (right_pwm < -T5_REAR4_MAX_PWM) right_pwm = -T5_REAR4_MAX_PWM;

	/* Deadzone-free launch: avoid sub-stiction PWM ramp on standstill reverse start */

	s_st.error = err;
	s_st.left_pwm = left_pwm;
	s_st.right_pwm = right_pwm;

	if ((cnt == 0U) && (rear4_abs_f(err) >= 2.5f))
	{
		s_st.action = T5_REAR4_ACT_LOST_REC;
	}
	else if (err < -0.5f)
	{
		s_st.action = T5_REAR4_ACT_TAIL_LEFT;
	}
	else if (err > 0.5f)
	{
		s_st.action = T5_REAR4_ACT_TAIL_RIGHT;
	}
	else
	{
		s_st.action = T5_REAR4_ACT_STRAIGHT;
	}

	robot_set_motor(left_pwm, right_pwm);
}

T5RearStatus_t T5Rear_GetStatus(void)
{
	return s_st;
}
