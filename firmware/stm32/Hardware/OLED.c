#include "OLED.h"
#include "OLED_Font.h"
#include "Delay.h"

#define OLED_W_SCL(x)   GPIO_WriteBit(OLED_SCL_PORT, OLED_SCL_PIN, (BitAction)(x))
#define OLED_W_SDA(x)   GPIO_WriteBit(OLED_SDA_PORT, OLED_SDA_PIN, (BitAction)(x))
#define OLED_R_SDA()    GPIO_ReadInputDataBit(OLED_SDA_PORT, OLED_SDA_PIN)

static void OLED_I2C_Delay(void)
{
	volatile uint8_t i = 8;
	while (i--)
	{
		__NOP();
	}
}

static void OLED_I2C_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(OLED_I2C_GPIO_CLK, ENABLE);

	/* Open-drain output works cleanly with the OLED module's onboard 4.7k pull-ups */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_OD;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_InitStructure.GPIO_Pin = OLED_SCL_PIN | OLED_SDA_PIN;
	GPIO_Init(GPIOB, &GPIO_InitStructure);

	OLED_W_SCL(1);
	OLED_W_SDA(1);
}

static void OLED_I2C_Start(void)
{
	OLED_W_SDA(1);
	OLED_W_SCL(1);
	OLED_I2C_Delay();
	OLED_W_SDA(0);
	OLED_I2C_Delay();
	OLED_W_SCL(0);
	OLED_I2C_Delay();
}

static void OLED_I2C_Stop(void)
{
	OLED_W_SDA(0);
	OLED_I2C_Delay();
	OLED_W_SCL(1);
	OLED_I2C_Delay();
	OLED_W_SDA(1);
	OLED_I2C_Delay();
}

/* Sends 1 byte and returns 1 if slave pulled SDA LOW (ACK), 0 if NACK. Never blocks. */
static uint8_t OLED_I2C_SendByte(uint8_t Byte)
{
	uint8_t i;
	uint8_t ack;

	for (i = 0; i < 8; i++)
	{
		OLED_W_SDA((Byte & (0x80U >> i)) ? 1 : 0);
		OLED_I2C_Delay();
		OLED_W_SCL(1);
		OLED_I2C_Delay();
		OLED_W_SCL(0);
		OLED_I2C_Delay();
	}

	/* Release SDA for slave ACK */
	OLED_W_SDA(1);
	OLED_I2C_Delay();
	OLED_W_SCL(1);
	OLED_I2C_Delay();
	ack = (OLED_R_SDA() == Bit_RESET) ? 1U : 0U;
	OLED_W_SCL(0);
	OLED_I2C_Delay();

	return ack;
}

static void OLED_WriteCommand(uint8_t Command)
{
	OLED_I2C_Start();
	OLED_I2C_SendByte(OLED_I2C_ADDR);
	OLED_I2C_SendByte(0x00);
	OLED_I2C_SendByte(Command);
	OLED_I2C_Stop();
}

static void OLED_WriteData(uint8_t Data)
{
	OLED_I2C_Start();
	OLED_I2C_SendByte(OLED_I2C_ADDR);
	OLED_I2C_SendByte(0x40);
	OLED_I2C_SendByte(Data);
	OLED_I2C_Stop();
}

static void OLED_SetCursor(uint8_t Y, uint8_t X)
{
	OLED_I2C_Start();
	OLED_I2C_SendByte(OLED_I2C_ADDR);
	OLED_I2C_SendByte(0x00);
	OLED_I2C_SendByte((uint8_t)(0xB0U | Y));
	OLED_I2C_SendByte((uint8_t)(0x10U | ((X & 0xF0U) >> 4)));
	OLED_I2C_SendByte((uint8_t)(0x00U | (X & 0x0FU)));
	OLED_I2C_Stop();
}

static void OLED_WriteDataBurst(const uint8_t *Data, uint8_t Len)
{
	uint8_t i;
	OLED_I2C_Start();
	OLED_I2C_SendByte(OLED_I2C_ADDR);
	OLED_I2C_SendByte(0x40);
	for (i = 0; i < Len; i++)
	{
		OLED_I2C_SendByte(Data[i]);
	}
	OLED_I2C_Stop();
}

static uint32_t OLED_Pow(uint32_t X, uint32_t Y)
{
	uint32_t Result = 1;
	while (Y--)
	{
		Result *= X;
	}
	return Result;
}

uint8_t OLED_CheckDevice(void)
{
	uint8_t ack;
	OLED_I2C_Start();
	ack = OLED_I2C_SendByte(OLED_I2C_ADDR);
	OLED_I2C_Stop();
	return ack;
}

void OLED_Clear(void)
{
	uint8_t i, j;
	for (j = 0; j < 8; j++)
	{
		OLED_SetCursor(j, 0);
		for (i = 0; i < 128; i++)
		{
			OLED_WriteData(0x00);
		}
	}
}

void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char)
{
	uint8_t idx;

	if (Line < 1 || Line > 4 || Column < 1 || Column > 16)
	{
		return;
	}

	if (Char < ' ' || Char > '~')
	{
		Char = ' ';
	}
	idx = (uint8_t)(Char - ' ');

	OLED_SetCursor((uint8_t)((Line - 1U) * 2U), (uint8_t)((Column - 1U) * 8U));
	OLED_WriteDataBurst(&OLED_F8x16[idx][0], 8);

	OLED_SetCursor((uint8_t)((Line - 1U) * 2U + 1U), (uint8_t)((Column - 1U) * 8U));
	OLED_WriteDataBurst(&OLED_F8x16[idx][8], 8);
}

void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String)
{
	uint8_t i;
	for (i = 0; String[i] != '\0'; i++)
	{
		if ((uint8_t)(Column + i) > 16U)
		{
			break;
		}
		OLED_ShowChar(Line, (uint8_t)(Column + i), String[i]);
	}
}

void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, (uint8_t)(Column + i),
		              (char)((Number / OLED_Pow(10U, (uint32_t)(Length - i - 1U))) % 10U + '0'));
	}
}

void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length)
{
	uint8_t i;
	uint32_t Number1;

	if (Number >= 0)
	{
		OLED_ShowChar(Line, Column, '+');
		Number1 = (uint32_t)Number;
	}
	else
	{
		OLED_ShowChar(Line, Column, '-');
		Number1 = (uint32_t)(-Number);
	}

	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, (uint8_t)(Column + i + 1U),
		              (char)((Number1 / OLED_Pow(10U, (uint32_t)(Length - i - 1U))) % 10U + '0'));
	}
}

void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length)
{
	uint8_t i;
	for (i = 0; i < Length; i++)
	{
		OLED_ShowChar(Line, (uint8_t)(Column + i),
		              (char)(((Number >> (Length - i - 1U)) & 0x01U) + '0'));
	}
}

uint8_t OLED_Init(void)
{
	uint8_t detected;

	OLED_I2C_Init();
	Delay_ms(100);  /* Wait for OLED internal charge pump / reset RC circuit */

	detected = OLED_CheckDevice();

	OLED_WriteCommand(0xAE); /* Display OFF */

	OLED_WriteCommand(0xD5); /* Display clock divide ratio / oscillator freq */
	OLED_WriteCommand(0x80);

	OLED_WriteCommand(0xA8); /* Multiplex ratio */
	OLED_WriteCommand(0x3F);

	OLED_WriteCommand(0xD3); /* Display offset */
	OLED_WriteCommand(0x00);

	OLED_WriteCommand(0x40); /* Display start line */

	OLED_WriteCommand(0xA1); /* Segment remap (normal left-to-right) */
	OLED_WriteCommand(0xC8); /* COM output scan direction (normal top-to-bottom) */

	OLED_WriteCommand(0xDA); /* COM pins hardware configuration */
	OLED_WriteCommand(0x12);

	OLED_WriteCommand(0x81); /* Contrast control */
	OLED_WriteCommand(0xCF);

	OLED_WriteCommand(0xD9); /* Pre-charge period */
	OLED_WriteCommand(0xF1);

	OLED_WriteCommand(0xDB); /* VCOMH deselect level */
	OLED_WriteCommand(0x30);

	OLED_WriteCommand(0xA4); /* Entire display ON (resume RAM content) */
	OLED_WriteCommand(0xA6); /* Normal display (non-inverted) */

	OLED_WriteCommand(0x8D); /* Charge pump setting */
	OLED_WriteCommand(0x14); /* Enable charge pump */

	OLED_WriteCommand(0xAF); /* Display ON */

	OLED_Clear();

	return detected;
}
