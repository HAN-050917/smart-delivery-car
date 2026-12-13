#ifndef TASK5_REAR_H
#define TASK5_REAR_H

#include "stm32f10x.h"

/* =========================================================================
 * Rear 4-Channel IR Line Sensor ("Reversing Camera" 4-Way) Driver & PID
 * Wiring (Frees PA9/PA10 for USART1 CH340C!):
 *   VCC -> 3.3V or MP1584 5.0V (DO NOT connect to VCCBAT 7.4~8.4V!)
 *   GND -> GND
 *   X1  -> PA15  (NOTE: Shared with S1 button on baseboard; JTAG disabled)
 *   X2  -> PB3   (JTAG disabled -> normal GPIO)
 *   X3  -> PB4   (JTAG disabled -> normal GPIO)
 *   X4  -> PB5
 *
 * Electrical Polarity (Yahboom 4-Channel IR Tracking Module):
 *   Black line detected -> Output LOW  (0), onboard channel LED ON
 *   White floor         -> Output HIGH (1), onboard channel LED OFF
 * ========================================================================= */
/* Pin wiring scheme switch for Rear 4-IR:
 *   0: Current wiring (X1=PA15, X2=PB3, X3=PB4, X4=PB5) - PA15 shared with S1 button!
 *   1: Competition wiring (X1=PB14, X2=PB15, X3=PB4, X4=PB5) - frees PA15 for S1 start button,
 *      keeps PB10/PB11 free for OpenMV USART3 and PB13/PB12 free for OLED!
 */
#define T5_IR4_PIN_SCHEME         1

#if (T5_IR4_PIN_SCHEME == 0)
#define T5_IR4_X1_PORT            GPIOA
#define T5_IR4_X1_PIN             GPIO_Pin_15     /* X1 -> PA15 */
#define T5_IR4_X2_PORT            GPIOB
#define T5_IR4_X2_PIN             GPIO_Pin_3      /* X2 -> PB3  */
#define T5_IR4_X3_PORT            GPIOB
#define T5_IR4_X3_PIN             GPIO_Pin_4      /* X3 -> PB4  */
#define T5_IR4_X4_PORT            GPIOB
#define T5_IR4_X4_PIN             GPIO_Pin_5      /* X4 -> PB5  */
#define T5_IR4_PIN_DESC_STR       "A15,B3,B4,B5"
#else
#define T5_IR4_X1_PORT            GPIOB
#define T5_IR4_X1_PIN             GPIO_Pin_14     /* X1 -> PB14 */
#define T5_IR4_X2_PORT            GPIOB
#define T5_IR4_X2_PIN             GPIO_Pin_15     /* X2 -> PB15 */
#define T5_IR4_X3_PORT            GPIOB
#define T5_IR4_X3_PIN             GPIO_Pin_4      /* X3 -> PB4  */
#define T5_IR4_X4_PORT            GPIOB
#define T5_IR4_X4_PIN             GPIO_Pin_5      /* X4 -> PB5  */
#define T5_IR4_PIN_DESC_STR       "B14,B15,B4,B5"
#endif

/* Default logic level when sensor is over BLACK line:
 *   0: Active-LOW  (Yahboom 4-channel standard: Black=0/LED ON, White=1/LED OFF)
 *   1: Active-HIGH (Inverted module: Black=1, White=0)
 */
#define T5_IR4_BLACK_LEVEL_DEFAULT    0U

/* Physical mounting direction (car's own LEFT -> RIGHT when facing forward):
 *   1: X4(PB5)  is Car REAR-LEFT .. X1(PA15) is Car REAR-RIGHT [Default for rear-mounted bar]
 *   0: X1(PA15) is Car REAR-LEFT .. X4(PB5)  is Car REAR-RIGHT
 */
#define T5_IR4_REVERSE_ORDER_DEFAULT  1U

/* =========================================================================
 * Tunable 4-Channel Reverse PID Tracking Parameters (10ms tick, PWM: 0~100)
 * Weights (Car Left -> Car Right): [-3, -1, +1, +3]
 * ========================================================================= */
#define T5_REAR4_BASE_SPEED            46      /* Slower reverse line-following PWM */
#define T5_REAR4_CORNER_SPEED          40      /* Slow further on outer-edge error */
#define T5_REAR4_BIAS_BASE_SPEED        46      /* Reverse speed while selecting the sibling branch */
#define T5_REAR4_BIAS_CORNER_SPEED     40
#define T5_REAR4_MAX_PWM               90      /* Max absolute PWM per wheel */

#define T5_REAR4_PID_KP_CENTER         14.0f   /* Keep small center-pair errors responsive */
#define T5_REAR4_PID_KP                20.0f   /* Quicker recovery when the line moves off center */
#define T5_REAR4_PID_KD                8.0f    /* Smooth derivative damping (avoids 4-bit jump spikes!) */
#define T5_REAR4_TURN_MAX              68.0f   /* Max differential steering term (prevents violent counter-spin!) */
#define T5_REAR4_LOST_ERR              3.0f    /* Virtual error for off-side line recovery */

#define T5_REAR4_SOFT_START_TICKS      15U     /* 150ms smooth ramp from standstill */
#define T5_REAR4_LOST_STOP_TICKS       200U    /* 2.0s off-side line loss safety brake (0=disable) */

typedef enum
{
	T5_REAR4_BIAS_CENTER = 0,  /* Normal 4-channel weighted centroid */
	T5_REAR4_BIAS_LEFT   = 1,  /* Prefer leftmost active sensor -> steers tail LEFT into left fork */
	T5_REAR4_BIAS_RIGHT  = 2   /* Prefer rightmost active sensor -> steers tail RIGHT into right fork */
} T5RearBias_t;

typedef enum
{
	T5_REAR4_ACT_IDLE = 0,
	T5_REAR4_ACT_STRAIGHT,
	T5_REAR4_ACT_TAIL_LEFT,
	T5_REAR4_ACT_TAIL_RIGHT,
	T5_REAR4_ACT_LOST_REC,
	T5_REAR4_ACT_STOP_BAR,
	T5_REAR4_ACT_LOST_STOP
} T5RearAction_t;

typedef struct
{
	uint8_t       raw_mask;         /* bit3=PA15(X1), bit2=PB3(X2), bit1=PB4(X3), bit0=PB5(X4) */
	uint8_t       line_mask;        /* bit3=Car-Left .. bit0=Car-Right, 1=BLACK, 0=WHITE */
	uint8_t       active_cnt;       /* Number of probes detecting black (0..4) */
	float         error;            /* Weighted centroid error (-3.5 .. +3.5) */
	int16_t       left_pwm;         /* Commanded left motor PWM (-100..+100) */
	int16_t       right_pwm;        /* Commanded right motor PWM (-100..+100) */
	T5RearAction_t action;           /* Current reverse action */
} T5RearStatus_t;

/* Returns raw 4-bit mask: bit3=PA15(X1), bit2=PB3(X2), bit1=PB4(X3), bit0=PB5(X4) */
uint8_t T5Ir4_ReadRawMask(void);

/* Returns normalized 4-bit black-line mask: bit3=Car-Left .. bit0=Car-Right (1=black) */
uint8_t T5Ir4_ReadLineMask(void);

/* Returns count of active black channels (0..4) */
uint8_t T5Ir4_CountBits(uint8_t mask4);

/* Returns 1 if transverse stop bar detected (all 4 black, or >=3 spanning both outer edges) */
uint8_t T5Ir4_IsStopBar(uint8_t line_mask4);

void T5Rear_Reset(void);
void T5Rear_SetBias(T5RearBias_t bias);
void T5Rear_UpdateEx(uint8_t allow_stop_bar_brake);
T5RearStatus_t T5Rear_GetStatus(void);

#endif
