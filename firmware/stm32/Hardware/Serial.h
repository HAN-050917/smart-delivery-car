#ifndef __SERIAL_H
#define __SERIAL_H

#include "stm32f10x.h"

/* USART1 on PA9 (TX) / PA10 (RX), connected to green expansion board CH340C */
void Serial_Init(uint32_t baudrate);
void Serial_SendByte(uint8_t byte);
void Serial_SendString(const char *str);
void Serial_SendSignedInt(int32_t num);
void Serial_SendTrackDebug(uint8_t line_mask, int16_t err_x10, int16_t left_pwm, int16_t right_pwm, uint8_t running);
uint8_t Serial_HasRxByte(void);
uint8_t Serial_ReadByte(void);

#endif
