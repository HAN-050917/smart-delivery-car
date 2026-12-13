#ifndef __ROBOT_H
#define __ROBOT_H

#include "stm32f10x.h"

/* Global L/R mechanical speed-mismatch compensation (applied inside robot_set_motor):
 *   > 0: boosts |right| & reduces |left| to counter mechanical rightward drift
 *   < 0: boosts |left|  & reduces |right| to counter mechanical leftward drift
 * Live-tunable in standby via IR [100+]/[200+] or UART1 ']'/'[' (range -20..+20).
 */
#define ROBOT_RIGHT_TRIM_DEFAULT    7
#define ROBOT_RIGHT_TRIM_MAX        20

void robot_Init(void);
void robot_speed(uint8_t left1_speed, uint8_t left2_speed, uint8_t right1_speed, uint8_t right2_speed);

/* Differential motor control: left_speed, right_speed in [-100, +100] */
void robot_set_motor(int16_t left_speed, int16_t right_speed);

/* Get/set runtime L/R motor mechanical balance trim (clamped to [-ROBOT_RIGHT_TRIM_MAX, +ROBOT_RIGHT_TRIM_MAX]) */
void   robot_set_right_trim(int8_t trim);
int8_t robot_get_right_trim(void);

/* Basic motion helper functions (compatible with ZY10A-STM32) */
void makerobo_run(int8_t speed, uint16_t time);
void makerobo_brake(uint16_t time);
void makerobo_Left(int8_t speed, uint16_t time);
void makerobo_Spin_Left(int8_t speed, uint16_t time);
void makerobo_Right(int8_t speed, uint16_t time);
void makerobo_Spin_Right(int8_t speed, uint16_t time);
void makerobo_back(int8_t speed, uint16_t time);

#endif
