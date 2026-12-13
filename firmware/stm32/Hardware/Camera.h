#ifndef __CAMERA_H
#define __CAMERA_H

#include "stm32f10x.h"
#include "OLED.h"

/* =========================================================================
 * Camera Module Reserved Interface (OpenMV H7 Plus / Mock Debug Dual Backend)
 *
 * Backend Selection:
 *   0 (CAMERA_BACKEND_MOCK)             : Software mock + UART1 live injection ('a'..'d').
 *   1 (CAMERA_BACKEND_USART3)           : Hardware USART3 (PB10=TX, PB11=RX, 115200 8N1).
 *                                         Requires OLED on PB13/PB12 (OLED_PIN_SCHEME_PB10_PB11 = 0).
 *   2 (CAMERA_BACKEND_SOFTUART_PB12_PB13): Hardware-timed (TIM1 + EXTI13) SoftUART on
 *                                         PB12=TX -> OpenMV PB11(P5/RX),
 *                                         PB13=RX <- OpenMV PB10(P4/TX) at 9600 8N1.
 *                                         Keeps OLED untouched on PB10/PB11 (OLED_PIN_SCHEME_PB10_PB11 = 1)!
 *
 * OpenMV Binary Frame Protocol (115200 for USART3, 9600 for SoftUART):
 *   STM32 -> OpenMV (6 bytes): [0xAA, 0x55, CMD, PARAM, (CMD^PARAM), 0x0D]
 *     CMD=0x00: Stop/Idle   CMD=0x01: Start Recognize (PARAM=1:Card1, 2:Card2)
 *   OpenMV -> STM32 (6 bytes): [0xAA, 0x55, 0x81, ASCII('A'..'D'), CONF(0..100), CHK]
 *     CHK = 0x81 ^ ASCII ^ CONF
 *   Optional ASCII fallback (when CAMERA_ALLOW_RAW_ASCII == 1):
 *     OpenMV may send plain 'A'/'B'/'C'/'D' bytes directly during early bring-up.
 * ========================================================================= */
#define CAMERA_BACKEND_MOCK                 0
#define CAMERA_BACKEND_USART3               1
#define CAMERA_BACKEND_SOFTUART_PB12_PB13   2

#define CAMERA_BACKEND_MODE                 CAMERA_BACKEND_SOFTUART_PB12_PB13

#if ((CAMERA_BACKEND_MODE == CAMERA_BACKEND_USART3) && (OLED_PIN_SCHEME_PB10_PB11 == 1))
#error "Pin conflict: OpenMV USART3 uses PB10/PB11! Set OLED_PIN_SCHEME_PB10_PB11 = 0 in OLED.h (move OLED to PB13/PB12)."
#endif

#if ((CAMERA_BACKEND_MODE == CAMERA_BACKEND_SOFTUART_PB12_PB13) && (OLED_PIN_SCHEME_PB10_PB11 == 0))
#error "Pin conflict: OpenMV SoftUART uses PB12/PB13! Set OLED_PIN_SCHEME_PB10_PB11 = 1 in OLED.h (keep OLED on PB10/PB11)."
#endif

/* UART OpenMV settings */
#define CAMERA_USART_BAUDRATE       115200U
#define CAMERA_SOFTUART_BAUDRATE    9600U   /* Exact 7500 ticks/bit @ 72MHz TIM1 (0.00% error) */
#define CAMERA_ALLOW_RAW_ASCII      1       /* 1: also accept raw 'A'..'D' bytes on USART3 */
#define CAMERA_VOTE_COUNT           3U      /* Consecutive identical frames needed to lock result */
#define CAMERA_HIGH_CONF_LOCK       90U     /* Instant lock if binary frame confidence >= 90 */

/* Mock backend defaults (for real-map debugging before OpenMV is mounted) */
#define CAM_MOCK_AUTO_DELAY_TICKS   120U    /* 1.2s simulated recognition (0 = wait for UART1 inject only) */
#define CAM_MOCK_CARD1_DEFAULT      CAM_LETTER_A
#define CAM_MOCK_CARD2_DEFAULT      CAM_LETTER_D

/* Request command codes (STM32 -> OpenMV) */
#define CAM_CMD_STOP                0x00U
#define CAM_CMD_RECOGNIZE           0x01U

typedef enum
{
	CAM_LETTER_NONE = 0,
	CAM_LETTER_A    = 1,
	CAM_LETTER_B    = 2,
	CAM_LETTER_C    = 3,
	CAM_LETTER_D    = 4
} CamLetter_t;

typedef enum
{
	CAM_ST_IDLE    = 0,
	CAM_ST_BUSY    = 1,
	CAM_ST_READY   = 2,
	CAM_ST_TIMEOUT = 3
} CamState_t;

void Camera_Init(void);

/* Start a non-blocking letter recognition request.
 * stage_id     : 1 = Card 1 at Start S, 2 = Card 2 at Zone 1
 * timeout_ticks: Timeout in 10ms ticks (e.g. 1400U = 14.0s < 15s rule)
 */
void Camera_RequestRecognize(uint8_t stage_id, uint16_t timeout_ticks);

/* Abort any active recognition and return camera to IDLE */
void Camera_Cancel(void);

/* Must be called every 10ms inside main control tick */
void Camera_Tick10ms(void);

/* Query current state & result */
CamState_t  Camera_GetState(void);
CamLetter_t Camera_GetResult(void);
uint8_t     Camera_GetConfidence(void);
uint16_t    Camera_GetElapsedTicks(void);

/* Diagnostic counters (for bench verification of UART / SoftUART link) */
uint32_t    Camera_GetRxByteCount(void);
uint32_t    Camera_GetTxCmdCount(void);
uint32_t    Camera_GetValidFrameCount(void);
uint8_t     Camera_GetLastRawByte(void);

/* Mock / Debug helpers (safe to call in either backend; useful for UART1 test injection) */
void        Camera_MockSetCards(CamLetter_t card1, CamLetter_t card2);
CamLetter_t Camera_MockGetCard1(void);
CamLetter_t Camera_MockGetCard2(void);
void        Camera_MockSetAutoDelay(uint16_t delay_ticks);
void        Camera_InjectLetter(CamLetter_t letter);

/* Conversion helpers */
char        Camera_LetterToChar(CamLetter_t letter);
CamLetter_t Camera_CharToLetter(uint8_t ch);
const char *Camera_BackendName(void);

#endif
