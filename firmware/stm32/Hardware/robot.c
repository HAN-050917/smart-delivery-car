#include "robot.h"
#include "PWM.h"
#include "Delay.h"

static int8_t s_right_trim = ROBOT_RIGHT_TRIM_DEFAULT;

void robot_Init(void)
{
	s_right_trim = ROBOT_RIGHT_TRIM_DEFAULT;
	PWM_Init();
	robot_speed(0, 0, 0, 0);
}

void robot_set_right_trim(int8_t trim)
{
	if (trim > ROBOT_RIGHT_TRIM_MAX)  trim = ROBOT_RIGHT_TRIM_MAX;
	if (trim < -ROBOT_RIGHT_TRIM_MAX) trim = -ROBOT_RIGHT_TRIM_MAX;
	s_right_trim = trim;
}

int8_t robot_get_right_trim(void)
{
	return s_right_trim;
}

/* 4-channel PWM speed output (TIM4: PB6/PB7 = Left, PB8/PB9 = Right) */
void robot_speed(uint8_t left1_speed, uint8_t left2_speed, uint8_t right1_speed, uint8_t right2_speed)
{
	if (left1_speed > 100)  left1_speed = 100;
	if (left2_speed > 100)  left2_speed = 100;
	if (right1_speed > 100) right1_speed = 100;
	if (right2_speed > 100) right2_speed = 100;

	TIM_SetCompare1(TIM4, left1_speed);
	TIM_SetCompare2(TIM4, left2_speed);
	TIM_SetCompare3(TIM4, right1_speed);
	TIM_SetCompare4(TIM4, right2_speed);
}

/* Signed differential motor control: [-100, +100]
 * Applies global L/R mechanical speed-mismatch compensation (s_right_trim):
 *   trim > 0: reduces |left| and boosts |right| (counters rightward mechanical drift)
 *   trim < 0: boosts |left| and reduces |right| (counters leftward mechanical drift)
 * Only applied when |speed| >= 20 so stop (0) and low-PWM edges never invert sign.
 */
void robot_set_motor(int16_t left_speed, int16_t right_speed)
{
	uint8_t l1 = 0, l2 = 0, r1 = 0, r2 = 0;

	if (s_right_trim != 0)
	{
		int16_t dec = (int16_t)(s_right_trim / 2);
		int16_t inc = (int16_t)((int16_t)s_right_trim - dec);

		if (left_speed >= 20)       left_speed = (int16_t)(left_speed - dec);
		else if (left_speed <= -20) left_speed = (int16_t)(left_speed + dec);

		if (right_speed >= 20)       right_speed = (int16_t)(right_speed + inc);
		else if (right_speed <= -20) right_speed = (int16_t)(right_speed - inc);
	}

	if (left_speed > 100)  left_speed = 100;
	if (left_speed < -100) left_speed = -100;
	if (right_speed > 100)  right_speed = 100;
	if (right_speed < -100) right_speed = -100;

	if (left_speed >= 0)
	{
		l1 = (uint8_t)left_speed;
		l2 = 0;
	}
	else
	{
		l1 = 0;
		l2 = (uint8_t)(-left_speed);
	}

	if (right_speed >= 0)
	{
		r1 = (uint8_t)right_speed;
		r2 = 0;
	}
	else
	{
		r1 = 0;
		r2 = (uint8_t)(-right_speed);
	}

	robot_speed(l1, l2, r1, r2);
}

void makerobo_run(int8_t speed, uint16_t time)
{
	if (speed > 100) speed = 100;
	if (speed < 0)   speed = 0;
	robot_speed((uint8_t)speed, 0, (uint8_t)speed, 0);
	if (time > 0) Delay_ms(time);
}

void makerobo_brake(uint16_t time)
{
	robot_speed(0, 0, 0, 0);
	if (time > 0) Delay_ms(time);
}

void makerobo_Left(int8_t speed, uint16_t time)
{
	if (speed > 100) speed = 100;
	if (speed < 0)   speed = 0;
	robot_speed(0, 0, (uint8_t)speed, 0);
	if (time > 0) Delay_ms(time);
}

void makerobo_Spin_Left(int8_t speed, uint16_t time)
{
	if (speed > 100) speed = 100;
	if (speed < 0)   speed = 0;
	robot_speed(0, (uint8_t)speed, (uint8_t)speed, 0);
	if (time > 0) Delay_ms(time);
}

void makerobo_Right(int8_t speed, uint16_t time)
{
	if (speed > 100) speed = 100;
	if (speed < 0)   speed = 0;
	robot_speed((uint8_t)speed, 0, 0, 0);
	if (time > 0) Delay_ms(time);
}

void makerobo_Spin_Right(int8_t speed, uint16_t time)
{
	if (speed > 100) speed = 100;
	if (speed < 0)   speed = 0;
	robot_speed((uint8_t)speed, 0, 0, (uint8_t)speed);
	if (time > 0) Delay_ms(time);
}

void makerobo_back(int8_t speed, uint16_t time)
{
	if (speed > 100) speed = 100;
	if (speed < 0)   speed = 0;
	robot_speed(0, (uint8_t)speed, 0, (uint8_t)speed);
	if (time > 0) Delay_ms(time);
}
