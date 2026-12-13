#include "Buzzer.h"
#include "Delay.h"

void Buzzer_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(BUZZER_GPIO_CLK, ENABLE);

	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_Out_PP;
	GPIO_InitStructure.GPIO_Pin = BUZZER_GPIO_PIN;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(BUZZER_GPIO_PORT, &GPIO_InitStructure);

	Buzzer_OFF();
}

void Buzzer_ON(void)
{
	GPIO_SetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
}

void Buzzer_OFF(void)
{
	GPIO_ResetBits(BUZZER_GPIO_PORT, BUZZER_GPIO_PIN);
}

void Buzzer_Beep(uint16_t duration_ms)
{
	Buzzer_ON();
	Delay_ms(duration_ms);
	Buzzer_OFF();
}

void Buzzer_BeepTimes(uint8_t count, uint16_t on_ms, uint16_t off_ms)
{
	uint8_t i;
	for (i = 0; i < count; i++)
	{
		Buzzer_ON();
		Delay_ms(on_ms);
		Buzzer_OFF();
		if (i + 1U < count)
		{
			Delay_ms(off_ms);
		}
	}
}
