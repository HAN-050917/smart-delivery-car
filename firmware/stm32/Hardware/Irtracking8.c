#include "Irtracking8.h"

void Irtracking8_Init(void)
{
	GPIO_InitTypeDef GPIO_InitStructure;

	RCC_APB2PeriphClockCmd(IR8_GPIO_CLK, ENABLE);

	/* Configure PA0~PA7 as floating inputs (matches Yahboom official IO driver) */
	GPIO_InitStructure.GPIO_Mode = GPIO_Mode_IN_FLOATING;
	GPIO_InitStructure.GPIO_Pin = IR8_GPIO_PINS;
	GPIO_InitStructure.GPIO_Speed = GPIO_Speed_50MHz;
	GPIO_Init(IR8_GPIO_PORT, &GPIO_InitStructure);
}

uint8_t Irtracking8_ReadRawMask(void)
{
	return (uint8_t)(GPIO_ReadInputData(IR8_GPIO_PORT) & 0x00FFU);
}

uint8_t Irtracking8_ReadLineMask(void)
{
	uint8_t raw = Irtracking8_ReadRawMask();
	uint8_t line_mask = 0;
	uint8_t i;

	for (i = 0; i < 8; i++)
	{
		uint8_t pin_bit = (uint8_t)((raw >> i) & 0x01U);
		uint8_t on_line = (pin_bit == IR8_LINE_ACTIVE_LEVEL) ? 1U : 0U;

		if (on_line)
		{
#if (IR8_REVERSE_ORDER == 0)
			/* i=0 (PA0/X1, Leftmost) -> bit7; i=7 (PA7/X8, Rightmost) -> bit0 */
			line_mask |= (uint8_t)(1U << (7U - i));
#else
			/* Reversed mounting: i=0 (PA0/X1) -> bit0; i=7 (PA7/X8) -> bit7 */
			line_mask |= (uint8_t)(1U << i);
#endif
		}
	}

	return line_mask;
}

void Irtracking8_ReadArray(uint8_t state[8])
{
	uint8_t line_mask = Irtracking8_ReadLineMask();
	uint8_t i;

	for (i = 0; i < 8; i++)
	{
		/* state[0] = Leftmost (X1), state[7] = Rightmost (X8) */
		state[i] = (uint8_t)((line_mask >> (7U - i)) & 0x01U);
	}
}
