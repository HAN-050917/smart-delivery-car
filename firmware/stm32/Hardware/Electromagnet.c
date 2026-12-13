#include "Electromagnet.h"

static uint8_t s_magnet_on = 0;

static void Electromagnet_WriteRaw(uint8_t on)
{
#if (ELECTROMAGNET_ACTIVE_HIGH == 1)
	if (on)
	{
		GPIO_SetBits(ELECTROMAGNET_GPIO_PORT, ELECTROMAGNET_GPIO_PIN);
	}
	else
	{
		GPIO_ResetBits(ELECTROMAGNET_GPIO_PORT, ELECTROMAGNET_GPIO_PIN);
	}
#else
	if (on)
	{
		GPIO_ResetBits(ELECTROMAGNET_GPIO_PORT, ELECTROMAGNET_GPIO_PIN);
	}
	else
	{
		GPIO_SetBits(ELECTROMAGNET_GPIO_PORT, ELECTROMAGNET_GPIO_PIN);
	}
#endif
}

void Electromagnet_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(ELECTROMAGNET_GPIO_CLK, ENABLE);

	/* Preload ODR to OFF state BEFORE enabling output driver to prevent power-on glitch */
	s_magnet_on = 0;
	Electromagnet_WriteRaw(0);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = ELECTROMAGNET_GPIO_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(ELECTROMAGNET_GPIO_PORT, &GPIO_InitStructure);

	Electromagnet_WriteRaw(0);
}

void Electromagnet_ON(void)
{
	s_magnet_on = 1;
	Electromagnet_WriteRaw(1);
}

void Electromagnet_OFF(void)
{
	s_magnet_on = 0;
	Electromagnet_WriteRaw(0);
}

void Electromagnet_Toggle(void)
{
	if (s_magnet_on)
	{
		Electromagnet_OFF();
	}
	else
	{
		Electromagnet_ON();
	}
}

void Electromagnet_Set(uint8_t on)
{
	if (on)
	{
		Electromagnet_ON();
	}
	else
	{
		Electromagnet_OFF();
	}
}

uint8_t Electromagnet_IsOn(void)
{
	return s_magnet_on;
}

uint8_t Electromagnet_ReadPinLevel(void)
{
	return (GPIO_ReadOutputDataBit(ELECTROMAGNET_GPIO_PORT, ELECTROMAGNET_GPIO_PIN) != Bit_RESET) ? 1U : 0U;
}
