#ifndef __OLED_H
#define __OLED_H

#include "stm32f10x.h"

/* =========================================================================
 * 0.96" 4-Pin IIC OLED (SSD1306, Address 0x78) Software I2C Pin Mapping
 *   VCC -> 3.3V (on Blue Pill / Expansion Board H1/H2 3.3V pin! DO NOT use VCCBAT!)
 *   GND -> GND
 *
 * Pin scheme switch:
 *   1: Official demo wiring (SCL=PB10, SDA=PB11) - matches current wiring.
 *   0: Final car wiring     (SCL=PB13, SDA=PB12) - frees PB10/PB11 for OpenMV USART3.
 * ========================================================================= */
#define OLED_PIN_SCHEME_PB10_PB11   1

#define OLED_I2C_GPIO_CLK       RCC_APB2Periph_GPIOB
#define OLED_SCL_PORT           GPIOB
#define OLED_SDA_PORT           GPIOB

#if (OLED_PIN_SCHEME_PB10_PB11 == 1)
#define OLED_SCL_PIN            GPIO_Pin_10
#define OLED_SDA_PIN            GPIO_Pin_11
#define OLED_PIN_DESC_STR       "SCL=PB10, SDA=PB11"
#else
#define OLED_SCL_PIN            GPIO_Pin_13
#define OLED_SDA_PIN            GPIO_Pin_12
#define OLED_PIN_DESC_STR       "SCL=PB13, SDA=PB12"
#endif

#define OLED_I2C_ADDR           0x78    /* 7-bit 0x3C << 1 */

/* Initializes GPIO & SSD1306. Returns 1 if OLED responded with I2C ACK, 0 if no ACK */
uint8_t OLED_Init(void);

/* Probes OLED I2C address 0x78. Returns 1 if ACK received, 0 otherwise */
uint8_t OLED_CheckDevice(void);

void OLED_Clear(void);
void OLED_ShowChar(uint8_t Line, uint8_t Column, char Char);
void OLED_ShowString(uint8_t Line, uint8_t Column, const char *String);
void OLED_ShowNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);
void OLED_ShowSignedNum(uint8_t Line, uint8_t Column, int32_t Number, uint8_t Length);
void OLED_ShowBinNum(uint8_t Line, uint8_t Column, uint32_t Number, uint8_t Length);

#endif
