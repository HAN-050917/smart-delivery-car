#include "RearIr4.h"
#include "robot.h"

/* Symmetric weights from Car REAR-LEFT (bit3) to Car REAR-RIGHT (bit0) */
static const int8_t s_rear4_weights[4] = { -3, -1, 1, 3 };

static uint8_t       s_black_level = REAR_IR4_BLACK_LEVEL_DEFAULT;
static uint8_t       s_reverse_order = REAR_IR4_REVERSE_ORDER_DEFAULT;
static float         s_prev_err = 0.0f;
static float         s_filt_d = 0.0f;
static float         s_last_valid_err = 0.0f;
static uint8_t       s_first_tick = 1;
static uint16_t      s_run_ticks = 0;
static uint16_t      s_lost_ticks = 0;
static Rear4Bias_t   s_bias = REAR4_BIAS_CENTER;
static Rear4Status_t s_st;

/* Branch-selection mask filter for 4-channel reverse tracking (bit3=Car-Left .. bit0=Car-Right):
 *   CENTER: pass through unchanged.
 *   LEFT  : keep leftmost active bit -> smoothly curves tail LEFT into sibling branch (A->B, C->D).
 *   RIGHT : keep rightmost active bit -> smoothly curves tail RIGHT into sibling branch (B->A, D->C).
 */
static uint8_t rear4_apply_bias_filter(uint8_t mask4, Rear4Bias_t bias)
{
	uint8_t i;
	/* Never split a centered 2-bit straight line (0110) - only pick branch at forks/wide/skew! */
	if ((bias == REAR4_BIAS_CENTER) || (mask4 == 0U) || (mask4 == 0x06U))
	{
		return mask4;
	}
	if (bias == REAR4_BIAS_LEFT)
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
	else /* REAR4_BIAS_RIGHT */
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

void RearIr4_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	/* Enable GPIOA, GPIOB and AFIO clocks */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO, ENABLE);

	/* CRITICAL: Release PA15 (JTDI), PB3 (JTDO), PB4 (NJTRST) from JTAG
	 * while keeping SWD (PA13/PA14) enabled!
	 */
	GPIO_PinRemapConfig(GPIO_Remap_SWJ_JTAGDisable, ENABLE);

	/* Configure X1..X4 individually so both pin schemes work cleanly */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;

	GPIO_InitStructure.GPIO_Pin = REAR_IR4_X1_PIN;
	GPIO_Init(REAR_IR4_X1_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = REAR_IR4_X2_PIN;
	GPIO_Init(REAR_IR4_X2_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = REAR_IR4_X3_PIN;
	GPIO_Init(REAR_IR4_X3_PORT, &GPIO_InitStructure);

	GPIO_InitStructure.GPIO_Pin = REAR_IR4_X4_PIN;
	GPIO_Init(REAR_IR4_X4_PORT, &GPIO_InitStructure);

	s_black_level = REAR_IR4_BLACK_LEVEL_DEFAULT;
	s_reverse_order = REAR_IR4_REVERSE_ORDER_DEFAULT;
	s_bias = REAR4_BIAS_CENTER;
	RearTrack4_Reset();
}

void RearTrack4_SetBias(Rear4Bias_t bias)
{
	s_bias = bias;
}

Rear4Bias_t RearTrack4_GetBias(void)
{
	return s_bias;
}

void RearIr4_SetBlackLevel(uint8_t black_level)
{
	s_black_level = (black_level != 0U) ? 1U : 0U;
}

uint8_t RearIr4_GetBlackLevel(void)
{
	return s_black_level;
}

void RearIr4_SetReverseOrder(uint8_t rev_order)
{
	s_reverse_order = (rev_order != 0U) ? 1U : 0U;
}

uint8_t RearIr4_GetReverseOrder(void)
{
	return s_reverse_order;
}

uint8_t RearIr4_ReadRawMask(void)
{
	uint8_t x1 = (GPIO_ReadInputDataBit(REAR_IR4_X1_PORT, REAR_IR4_X1_PIN) == Bit_SET) ? 1U : 0U; /* PA15 */
	uint8_t x2 = (GPIO_ReadInputDataBit(REAR_IR4_X2_PORT, REAR_IR4_X2_PIN) == Bit_SET) ? 1U : 0U; /* PB3  */
	uint8_t x3 = (GPIO_ReadInputDataBit(REAR_IR4_X3_PORT, REAR_IR4_X3_PIN) == Bit_SET) ? 1U : 0U; /* PB4  */
	uint8_t x4 = (GPIO_ReadInputDataBit(REAR_IR4_X4_PORT, REAR_IR4_X4_PIN) == Bit_SET) ? 1U : 0U; /* PB5  */

	return (uint8_t)((x1 << 3) | (x2 << 2) | (x3 << 1) | x4);
}

uint8_t RearIr4_ReadLineMask(void)
{
	uint8_t raw = RearIr4_ReadRawMask();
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

uint8_t RearIr4_CountBits(uint8_t mask4)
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

uint8_t RearIr4_IsStopBar(uint8_t line_mask4)
{
	uint8_t cnt = RearIr4_CountBits(line_mask4);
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

void RearTrack4_Reset(void)
{
	s_prev_err = 0.0f;
	s_filt_d = 0.0f;
	s_last_valid_err = 0.0f;
	s_first_tick = 1;
	s_run_ticks = 0;
	s_lost_ticks = 0;

	s_st.raw_mask = RearIr4_ReadRawMask();
	s_st.line_mask = RearIr4_ReadLineMask();
	s_st.active_cnt = RearIr4_CountBits(s_st.line_mask);
	s_st.error = 0.0f;
	s_st.left_pwm = 0;
	s_st.right_pwm = 0;
	s_st.action = REAR4_ACT_IDLE;
}

void RearTrack4_Update(void)
{
	RearTrack4_UpdateEx(1U);
}

void RearTrack4_UpdateEx(uint8_t allow_stop_bar_brake)
{
	uint8_t raw_mask = RearIr4_ReadRawMask();
	uint8_t line_mask = RearIr4_ReadLineMask();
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
	s_st.active_cnt = RearIr4_CountBits(line_mask);

	if (s_run_ticks < 60000U)
	{
		s_run_ticks++;
	}

	/* 1. Transverse stop bar (only when in CENTER mode; biased Y-fork mode ignores stop-bar) */
	if ((s_bias == REAR4_BIAS_CENTER) && RearIr4_IsStopBar(line_mask))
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
			s_st.action = REAR4_ACT_STOP_BAR;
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
			if ((s_bias != REAR4_BIAS_CENTER) && (s_lost_ticks >= 25U))
			{
				err = (s_bias == REAR4_BIAS_LEFT) ? (-2.2f) : 2.2f;
			}
			else
			{
				err = 0.0f;
			}
		}
		else
		{
#if (REAR4_LOST_STOP_TICKS > 0U)
			if ((s_bias == REAR4_BIAS_CENTER) && (s_lost_ticks >= REAR4_LOST_STOP_TICKS))
			{
				s_st.error = s_last_valid_err;
				s_st.left_pwm = 0;
				s_st.right_pwm = 0;
				s_st.action = REAR4_ACT_LOST_STOP;
				robot_set_motor(0, 0);
				return;
			}
#endif
			/* Line genuinely exited an outer sensor -> always recover BACK toward last_valid_err! */
			err = (s_last_valid_err < 0.0f) ? (-REAR4_LOST_ERR) : REAR4_LOST_ERR;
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

	kp_eff = (rear4_abs_f(err) <= 1.01f) ? REAR4_PID_KP_CENTER : REAR4_PID_KP;
	turn = (kp_eff * err) + (REAR4_PID_KD * s_filt_d);
	if (turn > REAR4_TURN_MAX)  turn = REAR4_TURN_MAX;
	if (turn < -REAR4_TURN_MAX) turn = -REAR4_TURN_MAX;

	if (s_bias != REAR4_BIAS_CENTER)
	{
		/* Controlled reverse speed during 60-deg sibling-branch K-turn (cleanly above deadzone) */
		base_rev = (rear4_abs_f(err) >= 2.5f) ? (-46) : (-52);
	}
	else
	{
		base_rev = (rear4_abs_f(err) >= 2.5f) ? (-REAR4_CORNER_SPEED) : (-REAR4_BASE_SPEED);
	}

	/* Reverse differential kinematics:
	 *   err < 0 (line on Car-LEFT)  -> turn < 0 -> Left slower reverse (base - turn), Right faster reverse (base + turn)
	 *                                              => tail swings LEFT onto the black line!
	 *   err > 0 (line on Car-RIGHT) -> turn > 0 -> Left faster reverse (base - turn), Right slower reverse (base + turn)
	 *                                              => tail swings RIGHT onto the black line!
	 */
	left_pwm  = base_rev - (int16_t)turn;
	right_pwm = base_rev + (int16_t)turn;

	if (left_pwm > REAR4_MAX_PWM)   left_pwm = REAR4_MAX_PWM;
	if (left_pwm < -REAR4_MAX_PWM)  left_pwm = -REAR4_MAX_PWM;
	if (right_pwm > REAR4_MAX_PWM)  right_pwm = REAR4_MAX_PWM;
	if (right_pwm < -REAR4_MAX_PWM) right_pwm = -REAR4_MAX_PWM;

	/* Deadzone-free launch: avoid sub-stiction PWM ramp on standstill reverse start */

	s_st.error = err;
	s_st.left_pwm = left_pwm;
	s_st.right_pwm = right_pwm;

	if ((cnt == 0U) && (rear4_abs_f(err) >= 2.5f))
	{
		s_st.action = REAR4_ACT_LOST_REC;
	}
	else if (err < -0.5f)
	{
		s_st.action = REAR4_ACT_TAIL_LEFT;
	}
	else if (err > 0.5f)
	{
		s_st.action = REAR4_ACT_TAIL_RIGHT;
	}
	else
	{
		s_st.action = REAR4_ACT_STRAIGHT;
	}

	robot_set_motor(left_pwm, right_pwm);
}

Rear4Status_t RearTrack4_GetStatus(void)
{
	return s_st;
}

const char *RearTrack4_ActionName(Rear4Action_t act)
{
	switch (act)
	{
		case REAR4_ACT_STRAIGHT:   return "BACK-STR  ";
		case REAR4_ACT_TAIL_LEFT:  return "TAIL-LEFT ";
		case REAR4_ACT_TAIL_RIGHT: return "TAIL-RIGHT";
		case REAR4_ACT_LOST_REC:   return "LOST-REC  ";
		case REAR4_ACT_STOP_BAR:   return "STOP-BAR  ";
		case REAR4_ACT_LOST_STOP:  return "LOST-STOP ";
		default:                   return "STANDBY   ";
	}
}
