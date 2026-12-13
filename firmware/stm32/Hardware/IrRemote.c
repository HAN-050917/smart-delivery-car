#include "IrRemote.h"

/* NEC falling-edge-to-falling-edge interval thresholds (microseconds) */
#define IR_LEADER_MIN_US    11800U  /* Standard 9.0ms + 4.5ms = 13500 us */
#define IR_LEADER_MAX_US    15200U
#define IR_REPEAT_MIN_US    9800U   /* Standard 9.0ms + 2.25ms = 11250 us */
#define IR_REPEAT_MAX_US    11799U
#define IR_BIT0_MIN_US      750U    /* Standard 560 + 560 = 1120 us */
#define IR_BIT0_MAX_US      1600U
#define IR_BIT1_MIN_US      1700U   /* Standard 560 + 1690 = 2250 us */
#define IR_BIT1_MAX_US      2850U

typedef enum
{
	IR_DEC_IDLE = 0,
	IR_DEC_RECV_BITS
} IrDecState_t;

static volatile IrDecState_t s_dec_state = IR_DEC_IDLE;
static volatile uint8_t      s_bit_cnt = 0;
static volatile uint32_t     s_shift_reg = 0;

static volatile uint8_t      s_key_ready = 0;
static volatile uint8_t      s_key_cmd = 0;
static volatile uint32_t     s_last_raw = 0;

static uint8_t               s_enabled = 1U;
static uint8_t               s_cooldown_ticks = 0;

void IrRemote_Init(void)
{
	GPIO_InitTypeDef        GPIO_InitStructure;
	EXTI_InitTypeDef        EXTI_InitStructure;
	NVIC_InitTypeDef        NVIC_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;

	/* 1. Configure TIM3 as 1 MHz (1 us) free-running 16-bit timestamp counter */
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);
	TIM_TimeBaseStructure.TIM_Period = 0xFFFFU;
	TIM_TimeBaseStructure.TIM_Prescaler = 72U - 1U;     /* 72 MHz / 72 = 1 MHz (1 us) */
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseInit(TIM3, &TIM_TimeBaseStructure);
	TIM_ClearFlag(TIM3, TIM_FLAG_Update);
	TIM_SetCounter(TIM3, 0);
	TIM_Cmd(TIM3, ENABLE);

	/* 2. Configure PA8 as pull-up input for onboard 38kHz IR receiver OUT */
	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_8;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* 3. Route PA8 -> EXTI_Line8 falling edge */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource8);
	EXTI_ClearITPendingBit(EXTI_Line8);

	EXTI_InitStructure.EXTI_Line = EXTI_Line8;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	/* 4. Enable EXTI9_5 NVIC channel (non-blocking <1.5us ISR) */
	NVIC_InitStructure.NVIC_IRQChannel = EXTI9_5_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 2;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	s_dec_state = IR_DEC_IDLE;
	s_bit_cnt = 0;
	s_shift_reg = 0;
	s_key_ready = 0;
	s_key_cmd = 0;
	s_last_raw = 0;
	s_enabled = 1U;
	s_cooldown_ticks = 0;
}

void IrRemote_SetEnable(uint8_t enable)
{
	s_enabled = (enable != 0U) ? 1U : 0U;
	if (!s_enabled)
	{
		s_dec_state = IR_DEC_IDLE;
		s_key_ready = 0;
	}
}

uint8_t IrRemote_IsEnabled(void)
{
	return s_enabled;
}

void IrRemote_Tick10ms(void)
{
	if (s_cooldown_ticks > 0U)
	{
		s_cooldown_ticks--;
	}
}

uint8_t IrRemote_PopKey(uint8_t *cmd_out)
{
	uint8_t cmd;

	if (!s_key_ready)
	{
		return 0U;
	}

	cmd = s_key_cmd;
	s_key_ready = 0;

	if (!s_enabled || (s_cooldown_ticks > 0U))
	{
		return 0U;
	}

	s_cooldown_ticks = IR_KEY_COOLDOWN_TICKS;
	if (cmd_out != 0)
	{
		*cmd_out = cmd;
	}
	return 1U;
}

uint32_t IrRemote_GetLastRawCode(void)
{
	return s_last_raw;
}

const char *IrRemote_KeyName(uint8_t cmd)
{
	switch (cmd)
	{
		case IR_KEY_CH_MINUS:  return "CH-";
		case IR_KEY_CH:        return "CH";
		case IR_KEY_CH_PLUS:   return "CH+";
		case IR_KEY_PREV:      return "PREV";
		case IR_KEY_NEXT:      return "NEXT";
		case IR_KEY_PLAY:      return "PLAY";
		case IR_KEY_VOL_MINUS: return "VOL-";
		case IR_KEY_VOL_PLUS:  return "VOL+";
		case IR_KEY_EQ:        return "EQ";
		case IR_KEY_0:         return "0";
		case IR_KEY_100_PLUS:  return "100+";
		case IR_KEY_200_PLUS:  return "200+";
		case IR_KEY_1:         return "1";
		case IR_KEY_2:         return "2";
		case IR_KEY_3:         return "3";
		case IR_KEY_4:         return "4";
		case IR_KEY_5:         return "5";
		case IR_KEY_6:         return "6";
		case IR_KEY_7:         return "7";
		case IR_KEY_8:         return "8";
		case IR_KEY_9:         return "9";
		default:               return "UNK";
	}
}

/* =========================================================================
 * Ultra-fast Non-Blocking EXTI8 Falling-Edge NEC Decoder (<1.5 us/edge)
 * ========================================================================= */
void EXTI9_5_IRQHandler(void)
{
	if (EXTI_GetITStatus(EXTI_Line8) != RESET)
	{
		uint16_t dt = TIM3->CNT;
		uint8_t  ovf = ((TIM3->SR & TIM_FLAG_Update) != 0U) ? 1U : 0U;

		/* Reset 1us counter immediately to measure interval to next falling edge */
		TIM3->CNT = 0U;
		TIM3->SR = (uint16_t)(~TIM_FLAG_Update);
		EXTI_ClearITPendingBit(EXTI_Line8);

		if (!s_enabled)
		{
			s_dec_state = IR_DEC_IDLE;
			return;
		}

		/* Idle gap >= 65.5ms: first falling edge of a new frame */
		if (ovf)
		{
			s_dec_state = IR_DEC_IDLE;
			s_bit_cnt = 0;
			return;
		}

		/* Leader pulse (9ms LOW + 4.5ms HIGH = 13.5ms) starts a 32-bit NEC frame */
		if ((dt >= IR_LEADER_MIN_US) && (dt <= IR_LEADER_MAX_US))
		{
			s_dec_state = IR_DEC_RECV_BITS;
			s_bit_cnt = 0;
			s_shift_reg = 0;
			return;
		}

		/* Repeat code (9ms LOW + 2.25ms HIGH = 11.25ms): ignore to prevent double-switch */
		if ((dt >= IR_REPEAT_MIN_US) && (dt <= IR_REPEAT_MAX_US))
		{
			s_dec_state = IR_DEC_IDLE;
			return;
		}

		if (s_dec_state == IR_DEC_RECV_BITS)
		{
			if ((dt >= IR_BIT0_MIN_US) && (dt <= IR_BIT0_MAX_US))
			{
				s_shift_reg <<= 1;
				s_bit_cnt++;
			}
			else if ((dt >= IR_BIT1_MIN_US) && (dt <= IR_BIT1_MAX_US))
			{
				s_shift_reg = (s_shift_reg << 1) | 1U;
				s_bit_cnt++;
			}
			else
			{
				/* Noise or framing glitch: abort cleanly */
				s_dec_state = IR_DEC_IDLE;
				s_bit_cnt = 0;
				return;
			}

			if (s_bit_cnt >= 32U)
			{
				uint8_t cmd     = (uint8_t)((s_shift_reg >> 8) & 0xFFU);
				uint8_t cmd_inv = (uint8_t)(s_shift_reg & 0xFFU);

				s_dec_state = IR_DEC_IDLE;
				s_bit_cnt = 0;

				/* Validate standard NEC command complement checksum */
				if ((uint8_t)(cmd ^ cmd_inv) == 0xFFU)
				{
					s_last_raw = s_shift_reg;
					s_key_cmd = cmd;
					s_key_ready = 1U;
				}
			}
		}
	}
}
