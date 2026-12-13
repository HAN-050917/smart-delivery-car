#include "Serial.h"

void Serial_Init(uint32_t baudrate)
{
	GPIO_InitTypeDef GPIO_InitStructure;
	USART_InitTypeDef USART_InitStructure;

	RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

	/* PA9: USART1_TX */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_9;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_AF_PP;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	/* PA10: USART1_RX */
	GPIO_InitStructure.GPIO_Pin = GPIO_Pin_10;
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_Init(GPIOA, &GPIO_InitStructure);

	USART_InitStructure.USART_BaudRate = baudrate;
	USART_InitStructure.USART_WordLength = USART_WordLength_8b;
	USART_InitStructure.USART_StopBits = USART_StopBits_1;
	USART_InitStructure.USART_Parity = USART_Parity_No;
	USART_InitStructure.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
	USART_InitStructure.USART_Mode = USART_Mode_Tx | USART_Mode_Rx;
	USART_Init(USART1, &USART_InitStructure);

	USART_Cmd(USART1, ENABLE);
}

void Serial_SendByte(uint8_t byte)
{
	while (USART_GetFlagStatus(USART1, USART_FLAG_TXE) == RESET);
	USART_SendData(USART1, byte);
}

void Serial_SendString(const char *str)
{
	while (*str != '\0')
	{
		Serial_SendByte((uint8_t)(*str));
		str++;
	}
}

void Serial_SendSignedInt(int32_t num)
{
	char buf[12];
	uint8_t idx = 0;
	uint32_t val;

	if (num < 0)
	{
		Serial_SendByte('-');
		val = (uint32_t)(-num);
	}
	else
	{
		val = (uint32_t)num;
	}

	if (val == 0)
	{
		Serial_SendByte('0');
		return;
	}

	while (val > 0 && idx < sizeof(buf))
	{
		buf[idx++] = (char)('0' + (val % 10U));
		val /= 10U;
	}

	while (idx > 0)
	{
		Serial_SendByte((uint8_t)buf[--idx]);
	}
}

void Serial_SendTrackDebug(uint8_t line_mask, int16_t err_x10, int16_t left_pwm, int16_t right_pwm, uint8_t running)
{
	uint8_t i;

	Serial_SendString(running ? "[RUN] PA7-0(L->R):" : "[WAIT] PA7-0(L->R):");
	for (i = 0; i < 8; i++)
	{
		uint8_t bit = (uint8_t)((line_mask >> (7U - i)) & 0x01U);
		Serial_SendByte((uint8_t)('0' + bit));
	}

	Serial_SendString(" ERR:");
	Serial_SendSignedInt(err_x10);
	Serial_SendString("/10 L:");
	Serial_SendSignedInt(left_pwm);
	Serial_SendString(" R:");
	Serial_SendSignedInt(right_pwm);
	Serial_SendString("\r\n");
}

uint8_t Serial_HasRxByte(void)
{
	if (USART_GetFlagStatus(USART1, USART_FLAG_ORE) != RESET)
	{
		(void)USART_ReceiveData(USART1);
	}
	return (USART_GetFlagStatus(USART1, USART_FLAG_RXNE) != RESET) ? 1U : 0U;
}

uint8_t Serial_ReadByte(void)
{
	return (uint8_t)USART_ReceiveData(USART1);
}
