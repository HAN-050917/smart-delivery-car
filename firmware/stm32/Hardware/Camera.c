#include "Camera.h"

#define CAMERA_HAS_SERIAL ((CAMERA_BACKEND_MODE == CAMERA_BACKEND_USART3) || \
                           (CAMERA_BACKEND_MODE == CAMERA_BACKEND_SOFTUART_PB12_PB13))

static CamState_t  s_cam_state = CAM_ST_IDLE;
static CamLetter_t s_cam_result = CAM_LETTER_NONE;
static uint8_t     s_cam_conf = 0;
static uint8_t     s_cam_stage = 1;
static uint16_t    s_cam_elapsed = 0;
static uint16_t    s_cam_timeout = 1400U;

/* Mock / simulation configuration */
static CamLetter_t s_mock_card1 = CAM_MOCK_CARD1_DEFAULT;
static CamLetter_t s_mock_card2 = CAM_MOCK_CARD2_DEFAULT;
#if (!CAMERA_HAS_SERIAL)
static uint16_t    s_mock_delay = CAM_MOCK_AUTO_DELAY_TICKS;
#endif

#if (CAMERA_HAS_SERIAL)
/* Voting filter for real vision backend */
static CamLetter_t s_vote_letter = CAM_LETTER_NONE;
static uint8_t     s_vote_cnt = 0;

#define CAM_RX_BUF_SIZE 64U
static volatile uint8_t s_rx_buf[CAM_RX_BUF_SIZE];
static volatile uint8_t s_rx_head = 0;
static volatile uint8_t s_rx_tail = 0;

static uint8_t s_parse_state = 0;
static uint8_t s_frame_type = 0;
static uint8_t s_frame_data1 = 0;
static uint8_t s_frame_data2 = 0;

static volatile uint32_t s_diag_rx_bytes = 0;
static volatile uint8_t  s_diag_last_raw = 0;
static uint32_t          s_diag_tx_cmds = 0;
static uint32_t          s_diag_valid_frames = 0;

static void Camera_PushRxByteISR(uint8_t data)
{
	uint8_t next = (uint8_t)((s_rx_head + 1U) % CAM_RX_BUF_SIZE);
	s_diag_rx_bytes++;
	s_diag_last_raw = data;
	if (next != s_rx_tail)
	{
		s_rx_buf[s_rx_head] = data;
		s_rx_head = next;
	}
}

static uint8_t Camera_PopRxByte(uint8_t *out)
{
	if (s_rx_head == s_rx_tail)
	{
		return 0U;
	}
	*out = s_rx_buf[s_rx_tail];
	s_rx_tail = (uint8_t)((s_rx_tail + 1U) % CAM_RX_BUF_SIZE);
	return 1U;
}

#if (CAMERA_BACKEND_MODE == CAMERA_BACKEND_USART3)
/* =========================================================================
 * Backend 1: Hardware USART3 (PB10=TX -> OpenMV P5, PB11=RX <- OpenMV P4)
 * ========================================================================= */
static void Camera_SerialHw_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;
	NVIC_InitTypeDef NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB, ENABLE);
	RCC_APB1PeriphClockCmd(RCC_APB1Periph_USART3, ENABLE);

	/* PB10: USART3_TX -> OpenMV P5 (RX) */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	/* PB11: USART3_RX <- OpenMV P4 (TX); pull-up prevents floating noise */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_11;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = CAMERA_USART_BAUDRATE;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART3, &USART_InitStructure);

	USART_ITConfig(USART3, USART_IT_RXNE, ENABLE);

	NVIC_InitStructure.NVIC_IRQChannel = USART3_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 1;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	USART_Cmd(USART3, ENABLE);
}

static void Camera_SerialHw_SendByte(uint8_t byte)
{
	while (USART_GetFlagStatus(USART3, USART_FLAG_TXE) == RESET);
	USART_SendData(USART3, byte);
}

static void Camera_SerialHw_SetRxEnable(uint8_t enable)
{
	(void)enable;
}

static uint8_t Camera_SerialHw_IsRxBusy(void)
{
	return 0U;
}

void USART3_IRQHandler(void)
{
	if (USART_GetITStatus(USART3, USART_IT_RXNE) != RESET)
	{
		uint8_t data = (uint8_t)(USART_ReceiveData(USART3) & 0xFFU);
		Camera_PushRxByteISR(data);
	}
	if (USART_GetFlagStatus(USART3, USART_FLAG_ORE) != RESET)
	{
		(void)USART_ReceiveData(USART3);
	}
}

#elif (CAMERA_BACKEND_MODE == CAMERA_BACKEND_SOFTUART_PB12_PB13)
/* =========================================================================
 * Backend 2: Hardware-Timed Software UART on PB12/PB13 (9600 8N1)
 *   STM32 PB12 (TX) -> OpenMV PB11 (P5 / UART3_RX)
 *   STM32 PB13 (RX) <- OpenMV PB10 (P4 / UART3_TX)
 *
 * Uses FREE TIM1 (72MHz, 7500 ticks/bit = exact 9600 bps, 0.00% error)
 * and EXTI_Line13 (falling edge start bit, priority 0) for jitter-free RX.
 * Keeps OLED completely untouched on PB10/PB11!
 * ========================================================================= */
#define SUART_BIT_TICKS     (72000000U / CAMERA_SOFTUART_BAUDRATE)  /* 7500 @ 9600 bps */
#define SUART_HALF_TICKS    (SUART_BIT_TICKS / 2U)                  /* 3750 @ 9600 bps */

static volatile uint8_t s_suart_rx_en = 0;
static volatile uint8_t s_suart_rx_active = 0;
static volatile uint8_t s_suart_rx_step = 0;
static volatile uint8_t s_suart_rx_byte = 0;

static void Camera_SerialHw_SetRxEnable(uint8_t enable)
{
	if (enable)
	{
		TIM1->CR1 &= (uint16_t)(~TIM_CR1_CEN);
		TIM1->SR   = (uint16_t)(~TIM_FLAG_Update);
		s_suart_rx_active = 0U;
		s_suart_rx_step = 0U;
		s_suart_rx_en = 1U;
		EXTI->PR   = EXTI_Line13;
		EXTI->IMR |= EXTI_Line13;
	}
	else
	{
		s_suart_rx_en = 0U;
		EXTI->IMR &= (uint32_t)(~EXTI_Line13);
		EXTI->PR   = EXTI_Line13;
		TIM1->CR1 &= (uint16_t)(~TIM_CR1_CEN);
		TIM1->SR   = (uint16_t)(~TIM_FLAG_Update);
		s_suart_rx_active = 0U;
		s_suart_rx_step = 0U;
	}
}

static uint8_t Camera_SerialHw_IsRxBusy(void)
{
	return s_suart_rx_active;
}

static void Camera_SerialHw_Init(void)
{
	GPIO_InitTypeDef        GPIO_InitStructure;
	EXTI_InitTypeDef        EXTI_InitStructure;
	TIM_TimeBaseInitTypeDef TIM_TimeBaseStructure;
	NVIC_InitTypeDef        NVIC_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOB | RCC_APB2Periph_AFIO | RCC_APB2Periph_TIM1, ENABLE);

	/* PB12: SoftUART TX -> OpenMV PB11 (P5/RX); preset HIGH before PP init (idle = HIGH) */
	GPIO_SetBits(GPIOB, GPIO_Pin_12);
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_12;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	/* PB13: SoftUART RX <- OpenMV PB10 (P4/TX); pull-up keeps idle HIGH */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_13;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IPU;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	/* Route PB13 -> EXTI_Line13 falling edge (UART Start bit) */
	GPIO_EXTILineConfig(GPIO_PortSourceGPIOB, GPIO_PinSource13);
	EXTI_ClearITPendingBit(EXTI_Line13);
	EXTI_InitStructure.EXTI_Line = EXTI_Line13;
	EXTI_InitStructure.EXTI_Mode = EXTI_Mode_Interrupt;
	EXTI_InitStructure.EXTI_Trigger = EXTI_Trigger_Falling;
	EXTI_InitStructure.EXTI_LineCmd = ENABLE;
	EXTI_Init(&EXTI_InitStructure);

	/* Configure TIM1 at full 72 MHz (PSC=0), ARPE=0 for immediate ARR reload */
	TIM_TimeBaseStructInit(&TIM_TimeBaseStructure);
	TIM_TimeBaseStructure.TIM_Prescaler = 0U;
	TIM_TimeBaseStructure.TIM_Period = (uint16_t)(SUART_BIT_TICKS - 1U);
	TIM_TimeBaseStructure.TIM_ClockDivision = TIM_CKD_DIV1;
	TIM_TimeBaseStructure.TIM_CounterMode = TIM_CounterMode_Up;
	TIM_TimeBaseStructure.TIM_RepetitionCounter = 0U;
	TIM_TimeBaseInit(TIM1, &TIM_TimeBaseStructure);
	TIM_ARRPreloadConfig(TIM1, DISABLE);
	TIM_ClearFlag(TIM1, TIM_FLAG_Update);
	TIM_ITConfig(TIM1, TIM_IT_Update, ENABLE);
	TIM_Cmd(TIM1, DISABLE);

	/* Highest preemption priority (0) for exact UART bit sampling */
	NVIC_InitStructure.NVIC_IRQChannel = EXTI15_10_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	NVIC_InitStructure.NVIC_IRQChannel = TIM1_UP_IRQn;
	NVIC_InitStructure.NVIC_IRQChannelPreemptionPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelSubPriority = 0;
	NVIC_InitStructure.NVIC_IRQChannelCmd = ENABLE;
	NVIC_Init(&NVIC_InitStructure);

	/* Keep RX disabled until Camera_RequestRecognize() (zero overhead while driving) */
	Camera_SerialHw_SetRxEnable(0U);
}

static void Camera_SoftUART_BitDelay(void)
{
	SysTick->LOAD = (uint32_t)(SUART_BIT_TICKS - 1U);
	SysTick->VAL  = 0U;
	SysTick->CTRL = 0x00000005U;
	while ((SysTick->CTRL & 0x00010000U) == 0U);
	SysTick->CTRL = 0x00000004U;
}

static void Camera_SerialHw_SendByte(uint8_t byte)
{
	uint8_t i;

	/* Start bit (LOW) */
	GPIO_ResetBits(GPIOB, GPIO_Pin_12);
	Camera_SoftUART_BitDelay();

	/* 8 Data bits, LSB first */
	for (i = 0; i < 8U; i++)
	{
		if (byte & 0x01U) GPIO_SetBits(GPIOB, GPIO_Pin_12);
		else              GPIO_ResetBits(GPIOB, GPIO_Pin_12);
		byte >>= 1;
		Camera_SoftUART_BitDelay();
	}

	/* Stop bit (HIGH) + 1 extra stop bit margin for rock-solid framing */
	GPIO_SetBits(GPIOB, GPIO_Pin_12);
	Camera_SoftUART_BitDelay();
	Camera_SoftUART_BitDelay();
}

void EXTI15_10_IRQHandler(void)
{
	if (EXTI_GetITStatus(EXTI_Line13) != RESET)
	{
		EXTI->PR = EXTI_Line13;

		if (!s_suart_rx_en)
		{
			return;
		}

		/* Mask EXTI13 during byte reception; sample Start bit center at +0.5 bit */
		EXTI->IMR &= (uint32_t)(~EXTI_Line13);
		s_suart_rx_active = 1U;
		s_suart_rx_step = 0U;
		s_suart_rx_byte = 0U;

		TIM1->CR1 &= (uint16_t)(~TIM_CR1_CEN);
		TIM1->CNT  = 0U;
		TIM1->ARR  = (uint16_t)(SUART_HALF_TICKS - 1U);
		TIM1->SR   = (uint16_t)(~TIM_FLAG_Update);
		TIM1->CR1 |= TIM_CR1_CEN;
	}
}

void TIM1_UP_IRQHandler(void)
{
	if (TIM_GetITStatus(TIM1, TIM_IT_Update) != RESET)
	{
		uint8_t bit_val;
		TIM1->SR = (uint16_t)(~TIM_FLAG_Update);
		bit_val = (GPIO_ReadInputDataBit(GPIOB, GPIO_Pin_13) == Bit_SET) ? 1U : 0U;

		if (s_suart_rx_step == 0U)
		{
			/* Verify valid LOW start bit at +0.5 bit center */
			if (bit_val != 0U)
			{
				TIM1->CR1 &= (uint16_t)(~TIM_CR1_CEN);
				s_suart_rx_active = 0U;
				if (s_suart_rx_en)
				{
					EXTI->PR   = EXTI_Line13;
					EXTI->IMR |= EXTI_Line13;
				}
				return;
			}
			/* Switch immediately (ARPE=0) to exact 1.0-bit period for bits 0..7 & stop */
			TIM1->ARR = (uint16_t)(SUART_BIT_TICKS - 1U);
			s_suart_rx_step = 1U;
		}
		else if (s_suart_rx_step <= 8U)
		{
			if (bit_val != 0U)
			{
				s_suart_rx_byte |= (uint8_t)(1U << (s_suart_rx_step - 1U));
			}
			s_suart_rx_step++;
		}
		else
		{
			/* Sampled Stop bit center at +9.5 bits; stop TIM1 & re-arm EXTI13 with 52us margin */
			TIM1->CR1 &= (uint16_t)(~TIM_CR1_CEN);
			s_suart_rx_active = 0U;
			if (bit_val != 0U)
			{
				Camera_PushRxByteISR(s_suart_rx_byte);
			}
			if (s_suart_rx_en)
			{
				EXTI->PR   = EXTI_Line13;
				EXTI->IMR |= EXTI_Line13;
			}
		}
	}
}
#endif /* CAMERA_BACKEND_USART3 / CAMERA_BACKEND_SOFTUART_PB12_PB13 */

static void Camera_SendCmd(uint8_t cmd, uint8_t param)
{
	uint8_t chk = (uint8_t)(cmd ^ param);
	s_diag_tx_cmds++;
	Camera_SerialHw_SendByte(0xAAU);
	Camera_SerialHw_SendByte(0x55U);
	Camera_SerialHw_SendByte(cmd);
	Camera_SerialHw_SendByte(param);
	Camera_SerialHw_SendByte(chk);
	Camera_SerialHw_SendByte(0x0DU);
}

static void Camera_AcceptVote(CamLetter_t letter, uint8_t conf)
{
	if (letter == CAM_LETTER_NONE)
	{
		return;
	}

	if (conf >= CAMERA_HIGH_CONF_LOCK)
	{
		s_cam_result = letter;
		s_cam_conf = conf;
		s_cam_state = CAM_ST_READY;
		Camera_SerialHw_SetRxEnable(0U);
		Camera_SendCmd(CAM_CMD_STOP, 0x00U);
		return;
	}

	if (letter == s_vote_letter)
	{
		s_vote_cnt++;
	}
	else
	{
		s_vote_letter = letter;
		s_vote_cnt = 1U;
	}

	if (s_vote_cnt >= CAMERA_VOTE_COUNT)
	{
		s_cam_result = letter;
		s_cam_conf = conf;
		s_cam_state = CAM_ST_READY;
		Camera_SerialHw_SetRxEnable(0U);
		Camera_SendCmd(CAM_CMD_STOP, 0x00U);
	}
}

static void Camera_ParseByte(uint8_t b)
{
	switch (s_parse_state)
	{
		case 0:
			if (b == 0xAAU)
			{
				s_parse_state = 1;
			}
#if (CAMERA_ALLOW_RAW_ASCII == 1)
			else
			{
				CamLetter_t raw_l = Camera_CharToLetter(b);
				if (raw_l != CAM_LETTER_NONE)
				{
					Camera_AcceptVote(raw_l, 80U);
				}
			}
#endif
			break;

		case 1:
			if (b == 0x55U)
			{
				s_parse_state = 2;
			}
			else if (b != 0xAAU)
			{
				s_parse_state = 0;
			}
			break;

		case 2:
			s_frame_type = b;
			s_parse_state = 3;
			break;

		case 3:
			s_frame_data1 = b;
			s_parse_state = 4;
			break;

		case 4:
			s_frame_data2 = b;
			s_parse_state = 5;
			break;

		case 5:
		{
			uint8_t expect = (uint8_t)(s_frame_type ^ s_frame_data1 ^ s_frame_data2);
			s_parse_state = 0;
			if ((b == expect) && (s_frame_type == 0x81U))
			{
				CamLetter_t l = Camera_CharToLetter(s_frame_data1);
				if (l != CAM_LETTER_NONE)
				{
					s_diag_valid_frames++;
					Camera_AcceptVote(l, s_frame_data2);
				}
			}
			break;
		}

		default:
			s_parse_state = 0;
			break;
	}
}
#endif /* CAMERA_HAS_SERIAL */

void Camera_Init(void)
{
	s_cam_state = CAM_ST_IDLE;
	s_cam_result = CAM_LETTER_NONE;
	s_cam_conf = 0;
	s_cam_stage = 1;
	s_cam_elapsed = 0;
	s_cam_timeout = 1400U;
#if (CAMERA_HAS_SERIAL)
	s_vote_letter = CAM_LETTER_NONE;
	s_vote_cnt = 0;
	s_rx_head = 0;
	s_rx_tail = 0;
	s_parse_state = 0;
	s_diag_rx_bytes = 0;
	s_diag_last_raw = 0;
	s_diag_tx_cmds = 0;
	s_diag_valid_frames = 0;
	Camera_SerialHw_Init();
	Camera_SendCmd(CAM_CMD_STOP, 0x00U);
#endif
}

void Camera_RequestRecognize(uint8_t stage_id, uint16_t timeout_ticks)
{
	s_cam_stage = (stage_id == 2U) ? 2U : 1U;
	s_cam_timeout = (timeout_ticks > 0U) ? timeout_ticks : 1400U;
	s_cam_elapsed = 0;
	s_cam_result = CAM_LETTER_NONE;
	s_cam_conf = 0;
	s_cam_state = CAM_ST_BUSY;

#if (CAMERA_HAS_SERIAL)
	s_vote_letter = CAM_LETTER_NONE;
	s_vote_cnt = 0;
	/* Flush stale RX bytes before starting a fresh recognition */
	s_rx_tail = s_rx_head;
	s_parse_state = 0;
	Camera_SerialHw_SetRxEnable(1U);
	Camera_SendCmd(CAM_CMD_RECOGNIZE, s_cam_stage);
#endif
}

void Camera_Cancel(void)
{
	s_cam_state = CAM_ST_IDLE;
#if (CAMERA_HAS_SERIAL)
	s_vote_letter = CAM_LETTER_NONE;
	s_vote_cnt = 0;
	Camera_SerialHw_SetRxEnable(0U);
	Camera_SendCmd(CAM_CMD_STOP, 0x00U);
#endif
}

void Camera_Tick10ms(void)
{
	if (s_cam_state != CAM_ST_BUSY)
	{
		return;
	}

	if (s_cam_elapsed < 60000U)
	{
		s_cam_elapsed++;
	}

#if (CAMERA_HAS_SERIAL)
	{
		uint8_t byte_val;
		while ((s_cam_state == CAM_ST_BUSY) && Camera_PopRxByte(&byte_val))
		{
			Camera_ParseByte(byte_val);
		}
		/* Re-send trigger every 0.5s while busy (skip if RX byte is mid-flight) */
		if ((s_cam_state == CAM_ST_BUSY) && ((s_cam_elapsed % 50U) == 0U) &&
		    (!Camera_SerialHw_IsRxBusy()))
		{
			Camera_SendCmd(CAM_CMD_RECOGNIZE, s_cam_stage);
		}
	}
#else
	if ((s_mock_delay > 0U) && (s_cam_elapsed >= s_mock_delay))
	{
		CamLetter_t mock_l = (s_cam_stage == 2U) ? s_mock_card2 : s_mock_card1;
		if (mock_l != CAM_LETTER_NONE)
		{
			s_cam_result = mock_l;
			s_cam_conf = 100U;
			s_cam_state = CAM_ST_READY;
		}
	}
#endif

	if ((s_cam_state == CAM_ST_BUSY) && (s_cam_elapsed >= s_cam_timeout))
	{
		s_cam_state = CAM_ST_TIMEOUT;
#if (CAMERA_HAS_SERIAL)
		Camera_SerialHw_SetRxEnable(0U);
		Camera_SendCmd(CAM_CMD_STOP, 0x00U);
#endif
	}
}

CamState_t Camera_GetState(void)
{
	return s_cam_state;
}

CamLetter_t Camera_GetResult(void)
{
	return s_cam_result;
}

uint8_t Camera_GetConfidence(void)
{
	return s_cam_conf;
}

uint16_t Camera_GetElapsedTicks(void)
{
	return s_cam_elapsed;
}

uint32_t Camera_GetRxByteCount(void)
{
#if (CAMERA_HAS_SERIAL)
	return s_diag_rx_bytes;
#else
	return 0U;
#endif
}

uint32_t Camera_GetTxCmdCount(void)
{
#if (CAMERA_HAS_SERIAL)
	return s_diag_tx_cmds;
#else
	return 0U;
#endif
}

uint32_t Camera_GetValidFrameCount(void)
{
#if (CAMERA_HAS_SERIAL)
	return s_diag_valid_frames;
#else
	return 0U;
#endif
}

uint8_t Camera_GetLastRawByte(void)
{
#if (CAMERA_HAS_SERIAL)
	return s_diag_last_raw;
#else
	return 0U;
#endif
}

void Camera_MockSetCards(CamLetter_t card1, CamLetter_t card2)
{
	if (card1 != CAM_LETTER_NONE)
	{
		s_mock_card1 = card1;
	}
	if (card2 != CAM_LETTER_NONE)
	{
		s_mock_card2 = card2;
	}
}

CamLetter_t Camera_MockGetCard1(void)
{
	return s_mock_card1;
}

CamLetter_t Camera_MockGetCard2(void)
{
	return s_mock_card2;
}

void Camera_MockSetAutoDelay(uint16_t delay_ticks)
{
#if (!CAMERA_HAS_SERIAL)
	s_mock_delay = delay_ticks;
#else
	(void)delay_ticks;
#endif
}

void Camera_InjectLetter(CamLetter_t letter)
{
	if ((s_cam_state == CAM_ST_BUSY) && (letter != CAM_LETTER_NONE))
	{
		s_cam_result = letter;
		s_cam_conf = 100U;
		s_cam_state = CAM_ST_READY;
#if (CAMERA_HAS_SERIAL)
		Camera_SerialHw_SetRxEnable(0U);
		Camera_SendCmd(CAM_CMD_STOP, 0x00U);
#endif
	}
}

char Camera_LetterToChar(CamLetter_t letter)
{
	switch (letter)
	{
		case CAM_LETTER_A: return 'A';
		case CAM_LETTER_B: return 'B';
		case CAM_LETTER_C: return 'C';
		case CAM_LETTER_D: return 'D';
		default:           return '?';
	}
}

CamLetter_t Camera_CharToLetter(uint8_t ch)
{
	if (ch == 'A' || ch == 'a') return CAM_LETTER_A;
	if (ch == 'B' || ch == 'b') return CAM_LETTER_B;
	if (ch == 'C' || ch == 'c') return CAM_LETTER_C;
	if (ch == 'D' || ch == 'd') return CAM_LETTER_D;
	return CAM_LETTER_NONE;
}

const char *Camera_BackendName(void)
{
#if (CAMERA_BACKEND_MODE == CAMERA_BACKEND_SOFTUART_PB12_PB13)
	return "SoftUART(PB12/PB13,9600)";
#elif (CAMERA_BACKEND_MODE == CAMERA_BACKEND_USART3)
	return "USART3(PB10/PB11,115200)";
#else
	return "MOCK(Reserved)";
#endif
}
