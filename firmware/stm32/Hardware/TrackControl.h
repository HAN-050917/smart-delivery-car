#ifndef __TRACKCONTROL_H
#define __TRACKCONTROL_H

#include "stm32f10x.h"

/* =========================================================================
 * Tunable 8-Channel Line Tracking Parameters (PWM Range: 0 ~ 100)
 * ========================================================================= */
#define TRACK_BASE_SPEED            64      /* Dynamic straightaway cruise PWM (empty) */
#define TRACK_CORNER_SPEED          44      /* Dynamic sharp-corner reduced PWM */
#define TRACK_MAX_PWM               95      /* Maximum absolute PWM output per motor */

#define TRACK_PID_KP                7.5f    /* Proportional steering gain on curves */
#define TRACK_PID_KP_CENTER         4.5f    /* Softer P gain near center (|err|<=1) to stop straight-line wobble */
#define TRACK_PID_KI                0.0f    /* Integral steering gain (usually 0 for IR line) */
#define TRACK_PID_KD                10.0f   /* Filtered derivative damping gain */
#define TRACK_INTEGRAL_MAX          30.0f   /* Anti-windup integral clamp */
#define TRACK_TURN_MAX              130.0f  /* Maximum PID differential correction */

#define TRACK_CORNER_ERR            7.5f    /* Virtual error injected on 90-deg sharp corners (smooth, no snap-spin) */

/* Behavior when all sensors detect black (crossroad vs stop bar):
 * 0: Treat as crossroad / T-junction and continue straight (recommended for tracks).
 * 1: Stop motors if all sensors remain black for TRACK_ALL_BLACK_STOP_TICKS (10ms/tick).
 */
#define TRACK_STOP_ON_ALL_BLACK     0
#define TRACK_ALL_BLACK_STOP_TICKS  15      /* 150ms */

/* Safety stop when line is completely lost (all white):
 * Set to 0 to keep spinning/searching indefinitely; >0 stops after N * 10ms.
 */
#define TRACK_LOST_STOP_TICKS       150     /* 1.5 seconds safety stop (prevents runaway spinning) */

typedef enum
{
	TRACK_BIAS_CENTER = 0,  /* Normal weighted centroid of all active sensors */
	TRACK_BIAS_LEFT   = 1,  /* Prefer leftmost <=2 consecutive bits (take LEFT fork / ignore RIGHT side-branch) */
	TRACK_BIAS_RIGHT  = 2   /* Prefer rightmost <=2 consecutive bits (take RIGHT fork / ignore LEFT side-branch) */
} TrackBias_t;

typedef struct
{
	uint8_t line_mask;      /* Raw bit7=X1 .. bit0=X8, 1=black line */
	uint8_t eff_mask;       /* Bias-filtered effective mask actually fed into PID */
	float   error;          /* Computed tracking error (-9.0 .. +9.0) */
	int16_t left_pwm;       /* Commanded left motor PWM (-100 .. +100) */
	int16_t right_pwm;      /* Commanded right motor PWM (-100 .. +100) */
	uint8_t line_lost;      /* 1 if currently in all-white recovery/stopped state */
	uint8_t auto_stopped;   /* 1 if safety-stopped due to prolonged line loss or stop bar */
} TrackStatus_t;

void Track_Init(void);
void Track_Reset(void);
void Track_SetBias(TrackBias_t bias);
TrackBias_t Track_GetBias(void);
void Track_SetSpeed(int16_t base_speed, int16_t corner_speed);
void Track_ResetSpeed(void);
void Track_Update(void);
void Track_UpdateWithMask(uint8_t line_mask);
uint8_t Track_CountBits8(uint8_t mask);
uint8_t Track_HasSplitFork(uint8_t mask);
TrackStatus_t Track_GetStatus(void);

#endif
