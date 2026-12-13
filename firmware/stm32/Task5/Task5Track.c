#include "Task5Track.h"
#include "robot.h"

/* Limit size optimization to this controller on Keil ARMCC 5. */
#if defined(__CC_ARM)
#pragma O2
#endif

/* Symmetric position weights for X1 (leftmost) .. X8 (rightmost) */
static const int8_t s_sensor_weights[8] = { -7, -5, -3, -1, 1, 3, 5, 7 };

static float         s_prev_err = 0.0f;
static float         s_filt_d = 0.0f;
static uint8_t       s_first_tick = 1;
static float         s_last_valid_err = 0.0f;
static float         s_integral = 0.0f;
static uint16_t      s_lost_ticks = 0;
static uint16_t      s_all_black_ticks = 0;
static T5TrackBias_t   s_bias = T5_TRACK_BIAS_CENTER;
static int16_t       s_base_speed = T5_TRACK_BASE_SPEED;
static int16_t       s_corner_speed = T5_TRACK_CORNER_SPEED;
static T5TrackStatus_t s_status;

static float abs_f(float x)
{
	return (x < 0.0f) ? (-x) : x;
}

uint8_t T5Track_CountBits8(uint8_t mask)
{
	uint8_t cnt = 0;
	uint8_t i;
	for (i = 0; i < 8; i++)
	{
		if ((mask >> i) & 0x01U)
		{
			cnt++;
		}
	}
	return cnt;
}

/* Returns 1 if mask contains >= 2 disconnected black clusters (e.g. 01100111 at Y-fork) */
uint8_t T5Track_HasSplitFork(uint8_t mask)
{
	uint8_t clusters = 0;
	uint8_t in_cluster = 0;
	uint8_t i;

	for (i = 0; i < 8; i++)
	{
		uint8_t bit = (uint8_t)((mask >> (7U - i)) & 0x01U);
		if (bit != 0U)
		{
			if (!in_cluster)
			{
				clusters++;
				in_cluster = 1;
			}
		}
		else
		{
			in_cluster = 0;
		}
	}
	return (clusters >= 2U) ? 1U : 0U;
}

/* Branch-selection mask filter:
 *   CENTER: pass through unchanged.
 *   LEFT  : keep at most 2 consecutive active bits starting from the leftmost active sensor.
 *           - On Y-fork (01100111 -> 01100000): cleanly steers onto LEFT branch!
 *           - On T_main crossing with right S-curve (00011111 -> 00011000): drives dead straight!
 *   RIGHT : keep at most 2 consecutive active bits starting from the rightmost active sensor.
 *           - On Y-fork (01100111 -> 00000011): cleanly steers onto RIGHT branch!
 *           - On T_main crossing with left S-curve (11111000 -> 00011000): drives dead straight!
 */
static uint8_t T5Track_ApplyBiasFilter(uint8_t mask, T5TrackBias_t bias)
{
	uint8_t eff = 0;
	uint8_t i;

	if ((bias == T5_TRACK_BIAS_CENTER) || (mask == 0U))
	{
		return mask;
	}

	if (bias == T5_TRACK_BIAS_LEFT)
	{
		uint8_t found = 0;
		uint8_t kept = 0;
		for (i = 0; i < 8; i++)
		{
			uint8_t b = (uint8_t)(1U << (7U - i));
			if ((mask & b) != 0U)
			{
				found = 1;
				eff |= b;
				kept++;
				if (kept >= 2U)
				{
					break;
				}
			}
			else if (found)
			{
				break;
			}
		}
		return eff;
	}
	else /* T5_TRACK_BIAS_RIGHT */
	{
		uint8_t found = 0;
		uint8_t kept = 0;
		for (i = 0; i < 8; i++)
		{
			uint8_t b = (uint8_t)(1U << i);
			if ((mask & b) != 0U)
			{
				found = 1;
				eff |= b;
				kept++;
				if (kept >= 2U)
				{
					break;
				}
			}
			else if (found)
			{
				break;
			}
		}
		return eff;
	}
}

void T5Track_Reset(void)
{
	s_prev_err = 0.0f;
	s_filt_d = 0.0f;
	s_first_tick = 1;
	s_last_valid_err = 0.0f;
	s_integral = 0.0f;
	s_lost_ticks = 0;
	s_all_black_ticks = 0;

	s_status.line_mask = 0;
	s_status.eff_mask = 0;
	s_status.error = 0.0f;
	s_status.left_pwm = 0;
	s_status.right_pwm = 0;
	s_status.line_lost = 0;
	s_status.auto_stopped = 0;
}

void T5Track_SetBias(T5TrackBias_t bias)
{
	s_bias = bias;
}

void T5Track_SetSpeed(int16_t base_speed, int16_t corner_speed)
{
	if (base_speed > T5_TRACK_MAX_PWM)   base_speed = T5_TRACK_MAX_PWM;
	if (base_speed < 0)               base_speed = 0;
	if (corner_speed > T5_TRACK_MAX_PWM) corner_speed = T5_TRACK_MAX_PWM;
	if (corner_speed < 0)             corner_speed = 0;
	s_base_speed = base_speed;
	s_corner_speed = corner_speed;
}

void T5Track_ResetSpeed(void)
{
	s_base_speed = T5_TRACK_BASE_SPEED;
	s_corner_speed = T5_TRACK_CORNER_SPEED;
}

void T5Track_UpdateWithMask(uint8_t line_mask)
{
	uint8_t eff_mask = T5Track_ApplyBiasFilter(line_mask, s_bias);
	uint8_t active_cnt = 0;
	int16_t weight_sum = 0;
	uint8_t i;

	uint8_t x1 = (uint8_t)((eff_mask >> 7) & 0x01U);
	uint8_t x2 = (uint8_t)((eff_mask >> 6) & 0x01U);
	uint8_t x3 = (uint8_t)((eff_mask >> 5) & 0x01U);
	uint8_t x4 = (uint8_t)((eff_mask >> 4) & 0x01U);
	uint8_t x5 = (uint8_t)((eff_mask >> 3) & 0x01U);
	uint8_t x6 = (uint8_t)((eff_mask >> 2) & 0x01U);
	uint8_t x7 = (uint8_t)((eff_mask >> 1) & 0x01U);
	uint8_t x8 = (uint8_t)((eff_mask >> 0) & 0x01U);

	float err = 0.0f;
	float kp_eff;
	float raw_d;
	float turn;
	int16_t base_speed;
	int16_t left_pwm;
	int16_t right_pwm;

	s_status.line_mask = line_mask;
	s_status.eff_mask = eff_mask;

	for (i = 0; i < 8; i++)
	{
		if ((eff_mask >> (7U - i)) & 0x01U)
		{
			active_cnt++;
			weight_sum += s_sensor_weights[i];
		}
	}

	/* 1. Crossroad / T-junction / All-black detection (only in CENTER bias mode) */
	if ((s_bias == T5_TRACK_BIAS_CENTER) && (active_cnt >= 6 || (x1 && x8 && active_cnt >= 4)))
	{
		s_lost_ticks = 0;
		s_status.line_lost = 0;
		s_all_black_ticks++;

#if (T5_TRACK_STOP_ON_ALL_BLACK == 1)
		if (s_all_black_ticks >= T5_TRACK_ALL_BLACK_STOP_TICKS)
		{
			s_status.error = 0.0f;
			s_status.left_pwm = 0;
			s_status.right_pwm = 0;
			s_status.auto_stopped = 1;
			robot_set_motor(0, 0);
			return;
		}
#endif
		err = 0.0f;
		s_last_valid_err = 0.0f;
	}
	/* 2. Sharp / 90-degree Left Corner (only in CENTER bias mode; require 4-bit L-corner so smooth S-curves never snap!) */
	else if ((s_bias == T5_TRACK_BIAS_CENTER) && x1 && x2 && x3 && x4 && !x7 && !x8)
	{
		s_lost_ticks = 0;
		s_all_black_ticks = 0;
		s_status.line_lost = 0;
		s_status.auto_stopped = 0;
		err = -T5_TRACK_CORNER_ERR;
		s_last_valid_err = err;
	}
	/* 3. Sharp / 90-degree Right Corner (only in CENTER bias mode; require 4-bit L-corner so smooth S-curves never snap!) */
	else if ((s_bias == T5_TRACK_BIAS_CENTER) && x5 && x6 && x7 && x8 && !x1 && !x2)
	{
		s_lost_ticks = 0;
		s_all_black_ticks = 0;
		s_status.line_lost = 0;
		s_status.auto_stopped = 0;
		err = T5_TRACK_CORNER_ERR;
		s_last_valid_err = err;
	}
	/* 4. Normal weighted-centroid tracking (or biased 1~2 bit cluster tracking) */
	else if (active_cnt > 0)
	{
		s_lost_ticks = 0;
		s_all_black_ticks = 0;
		s_status.line_lost = 0;
		s_status.auto_stopped = 0;
		err = (float)weight_sum / (float)active_cnt;
		s_last_valid_err = err;
	}
	/* 5. All white: line lost -> recover toward last seen direction (or bias direction) */
	else
	{
		s_all_black_ticks = 0;
		s_status.line_lost = 1;
		if (s_lost_ticks < 60000U)
		{
			s_lost_ticks++;
		}

#if (T5_TRACK_LOST_STOP_TICKS > 0)
		if (s_lost_ticks >= T5_TRACK_LOST_STOP_TICKS)
		{
			s_status.error = s_last_valid_err;
			s_status.left_pwm = 0;
			s_status.right_pwm = 0;
			s_status.auto_stopped = 1;
			robot_set_motor(0, 0);
			return;
		}
#endif

		if (s_last_valid_err < -1.0f)
		{
			err = -T5_TRACK_CORNER_ERR;
		}
		else if (s_last_valid_err > 1.0f)
		{
			err = T5_TRACK_CORNER_ERR;
		}
		else if (s_bias == T5_TRACK_BIAS_LEFT)
		{
			err = -T5_TRACK_CORNER_ERR;
		}
		else if (s_bias == T5_TRACK_BIAS_RIGHT)
		{
			err = T5_TRACK_CORNER_ERR;
		}
		else
		{
			/* Lost line right after going dead-straight (e.g. dashed line gap): go straight */
			err = 0.0f;
		}
	}

	/* Position PID calculation (10ms fixed sample period) */
	if (err == 0.0f)
	{
		s_integral = 0.0f;
	}
	else
	{
		s_integral += err;
		if (s_integral > T5_TRACK_INTEGRAL_MAX)  s_integral = T5_TRACK_INTEGRAL_MAX;
		if (s_integral < -T5_TRACK_INTEGRAL_MAX) s_integral = -T5_TRACK_INTEGRAL_MAX;
	}

	if (s_first_tick)
	{
		s_first_tick = 0;
		raw_d = 0.0f;
		s_filt_d = 0.0f;
	}
	else
	{
		raw_d = err - s_prev_err;
		/* 1st-order LPF on derivative to reject 1-tick IR sensor flicker */
		s_filt_d = 0.5f * s_filt_d + 0.5f * raw_d;
	}
	s_prev_err = err;

	/* Softer proportional gain near dead-center (|err|<=1) prevents straight-line fishtailing */
	kp_eff = (abs_f(err) <= 1.01f) ? T5_TRACK_PID_KP_CENTER : T5_TRACK_PID_KP;
	turn = (kp_eff * err) + (T5_TRACK_PID_KI * s_integral) + (T5_TRACK_PID_KD * s_filt_d);
	if (turn > T5_TRACK_TURN_MAX)  turn = T5_TRACK_TURN_MAX;
	if (turn < -T5_TRACK_TURN_MAX) turn = -T5_TRACK_TURN_MAX;

	/* 3-tier curvature-adaptive dynamic forward speed:
	 *   |err| <= 1.5 : full straightaway base speed (fast & crisp)
	 *   1.5 < |err| < 5.0 : smooth mid speed (stable on 180-deg hairpin & large C-arc)
	 *   |err| >= 5.0 : reduced corner speed (tight grip, never overshoots line)
	 */
	{
		float aerr = abs_f(err);
		if (aerr >= 5.0f)
		{
			base_speed = s_corner_speed;
		}
		else if (aerr > 1.5f)
		{
			base_speed = (int16_t)((s_base_speed + s_corner_speed) / 2);
		}
		else
		{
			base_speed = s_base_speed;
		}
	}

	/* Left error (err < 0) -> turn < 0 -> Left slower/reverse, Right faster -> turns LEFT
	 * Right error (err > 0) -> turn > 0 -> Left faster, Right slower/reverse -> turns RIGHT
	 */
	left_pwm  = base_speed + (int16_t)turn;
	right_pwm = base_speed - (int16_t)turn;

	if (left_pwm > T5_TRACK_MAX_PWM)   left_pwm = T5_TRACK_MAX_PWM;
	if (left_pwm < -T5_TRACK_MAX_PWM)  left_pwm = -T5_TRACK_MAX_PWM;
	if (right_pwm > T5_TRACK_MAX_PWM)  right_pwm = T5_TRACK_MAX_PWM;
	if (right_pwm < -T5_TRACK_MAX_PWM) right_pwm = -T5_TRACK_MAX_PWM;

	s_status.error = err;
	s_status.left_pwm = left_pwm;
	s_status.right_pwm = right_pwm;

	robot_set_motor(left_pwm, right_pwm);
}

T5TrackStatus_t T5Track_GetStatus(void)
{
	return s_status;
}
