#ifndef __COMPETITION_H
#define __COMPETITION_H

#include "stm32f10x.h"
#include "TrackControl.h"
#include "RearIr4.h"
#include "Camera.h"
#include "TaskConfig.h"

/* =========================================================================
 * SECE 9th Electronics Design Contest - Problem B (Smart Delivery Car)
 * Complete 5-Task Real-Map Mission Controller & Route Planner
 *
 * Map Topology (measured on official 170cm x 320cm map):
 *              B           A         (Y_AB->A: 31cm +60deg, Y_AB->B: 29cm -58deg)
 *               \         /
 *                 Y_AB               (T_main->Y_AB: 44.4cm, spine)
 *                   \
 *        S ~~~>--- T_main ---> [ E ] (E entry=+15cm, far red wall=+55.5cm, no black line)
 *                     \
 *                     Y_CD           (T_main->Y_CD: 45.4cm, spine)
 *                    /    \
 *                   C      D         (Y_CD->D: 29cm -55deg, Y_CD->C: 31cm +63deg)
 *   Each A/B/C/D dead-end box past stop-bar: depth=29.5cm, width=29.2cm, bar=15cm
 * ========================================================================= */

/* Default task selected on boot (1..5; configured per folder in User\TaskConfig.h!) */
#ifndef COMP_DEFAULT_TASK_ID
#define COMP_DEFAULT_TASK_ID            1
#endif
#define COMP_DEFAULT_TASK               ((CompTask_t)COMP_DEFAULT_TASK_ID)

/* Untethered power-on auto-start countdown (10ms ticks):
 *   0   : Wait for Start button or UART 's' (recommended for desk/cable debug)
 *   300 : 3.0s countdown on power-on then auto-start selected task (for cable-free floor run)
 */
#define COMP_AUTO_START_TICKS           0U

/* Task 5 has private mission parameters and controllers under Task5/. */
/* IR Remote (PA8) runtime lock policy:
 *   0 (Debug Mode - DEFAULT): Allows wireless E-STOP (0 / NEXT / PLAY) and live A-D scan inject while running.
 *   1 (Strict Contest Mode) : Disables EXTI8 IR reception once mission starts to block venue stray IR light.
 */
#define COMP_IR_LOCK_ON_RUN             0

/* =========================================================================
 * Real-Map Calibration Parameters (10ms per tick; tune on actual floor/battery)
 * Approximate cruise speed at PWM=50 is ~20~24 cm/s (~2.2 mm/tick).
 * ========================================================================= */

/* ---- Dynamic Speed Profile (Fast on straights, precision-slow at forks/bars) ---- */
#define COMP_CRUISE_PWM                 64      /* Empty straightaway cruise PWM (fast S-curve) */
#define COMP_CRUISE_CORNER_PWM          44      /* Empty sharp-corner PWM (180-deg hairpin grip) */
#define COMP_CARRY_PWM                  58      /* Carrying iron plate straightaway PWM */
#define COMP_CARRY_CORNER_PWM           40      /* Carrying iron plate sharp-corner PWM */
#define COMP_SPINE_FAST_PWM             58      /* Spine brisk departure after T_main 90-deg turn */
#define COMP_SPINE_FAST_CORNER_PWM      42
#define COMP_SPINE_CARRY_FAST_PWM       54
#define COMP_SPINE_CARRY_CORNER_PWM     38
#define COMP_SPINE_YFORK_PWM            48      /* Precision slow approach entering Y_AB / Y_CD */
#define COMP_SPINE_YFORK_CORNER_PWM     38
#define COMP_SPINE_CARRY_YFORK_PWM      46
#define COMP_SPINE_CARRY_YFORK_COR_PWM  36
#define COMP_BRANCH_PWM                 52      /* Branch approach to stop-bar (empty) */
#define COMP_BRANCH_CORNER_PWM          40
#define COMP_BRANCH_CARRY_PWM           46      /* Branch approach to stop-bar (carrying) */
#define COMP_BRANCH_CARRY_CORNER_PWM    36

/* Anti-stiction breakaway launch pulse (solves "car sits still until pushed"!) */
#define COMP_LAUNCH_BOOST_TICKS         10U     /* 100ms crisp breakaway kick from standstill */
#define COMP_LAUNCH_MIN_PWM             64      /* Guaranteed above 4WD + L298N static friction! */
#define COMP_START_BAR_CLEAR_TICKS      30U     /* 300ms straight clear when starting on Start S bar */
#define COMP_SOFT_START_TICKS           10U     /* Kept for compatibility */

/* Straight / crawl / squaring PWM (trim L/R independently if car drifts slightly straight) */
#define COMP_STRAIGHT_PWM_L             56      /* Cleanly above 4WD+L298N deadzone for consistent E-zone entry */
#define COMP_STRAIGHT_PWM_R             56
#define COMP_CRAWL_PWM_L                48
#define COMP_CRAWL_PWM_R                48
#define COMP_PARK_CRAWL_PWM_L           52      /* Above low-PWM deadzone asymmetry during box parking/unload */
#define COMP_PARK_CRAWL_PWM_R           52
#define COMP_SQUARE_FWD_PWM             54      /* Lagging wheel forward PWM when squaring on bar */
#define COMP_SQUARE_REV_PWM             (-34)   /* Leading wheel reverse PWM (above deadzone -> zero stall!) */
#define COMP_SQUARE_ENTRY_CAP_TICKS     20U     /* 200ms max single-side entry-edge pivot (prevents bar lockup) */
#define COMP_SQUARE_EXIT_CAP_TICKS      15U     /* 150ms max single-side exit-edge pivot (prevents bar lockup) */
#define COMP_SQUARE_TIMEOUT_TICKS       70U     /* 0.7s max total squaring window (never stalls) */

/* ---- Task 1: Start S -> E Zone Parking (Measured: E entry=+16.5cm, far red wall=+55.4cm) ----
 * Strategy: Track S-curve -> Front 8 sweeps T_main -> Full Brake Stop (300ms, kills yaw inertia!) ->
 *           Simultaneous Pure-Straight Launch (ZERO Rear-4 steering/squaring!) ->
 *           Passive Rear-4 T_main clear milestone (1.5s cap) + 120 ticks @ PWM 56 -> E Center!
 */
#define COMP_T1_TMAIN_MIN_TICKS         80U     /* 0.8s blanking (clears Start S bar; allows mid-track tests) */
#define COMP_T1_FRONT_ALL_REQ           7U      /* Simultaneous >=7 (30ms) OR latched all-8 (0xFF) within 100ms */
#define COMP_T1_STOP_PAUSE_TICKS        30U     /* 300ms full dead-stop on T_main before simultaneous straight launch */
#define COMP_T1_REAR_MIN_TICKS          30U     /* 300ms min pure-straight after launch before arming passive Rear-4 */
#define COMP_T1_REAR_TIMEOUT_TICKS      150U    /* 1.5s cap (~24-26cm) if Rear-4 misses T_main (prevents red-wall hit) */
#define COMP_T1_E_EXTRA_TICKS           150U    /* Calibrated on track (+30 from 120): Task 1 E-zone ONLY! (VOL+/VOL- +/-10) */

/* ---- T_main 90-deg Turn (Task 3 / Adv 1 / Adv 2 Leg 1) ---- */
#define COMP_TMAIN_MIN_TICKS            450U    /* 4.5s blanking clears Start S & 180-deg hairpin at higher cruise speed */
#define COMP_TMAIN_FRONT_ALL_REQ        7U      /* Require >=7 black (30ms) OR latched all-8 (0xFF) within 100ms */
#define COMP_TMAIN_NUDGE_TICKS          60U     /* ~10-12cm forward @ PWM=56 so axle aligns dead-on T_main under deadzone */
#define COMP_TURN90_SPIN_PWM            68      /* High-torque breakaway PWM (never stalls 4WD skid-steer!) */
#define COMP_TURN90_SEARCH_PWM          60      /* Closed-loop capture PWM (cleanly above 4WD skid-steer stiction!) */
#define COMP_TURN90_MIN_TICKS           18U     /* 180ms min spin + 30ms all-white confirmation before capture */
#define COMP_TURN90_BOOST_TICKS         90U     /* 0.90s anti-stall torque boost back to SPIN_PWM on low battery */
#define COMP_TURN90_MAX_TICKS           220U    /* 2.2s safety timeout */

/* ---- Spine -> Y-Fork (Dynamic Slowdown + Disturbance-Proof Verify + 60-deg Turn) -> Branch ---- */
#define COMP_SPINE_SLOWDOWN_TICKS       35U     /* Drop to precision Y-fork approach speed after 0.35s on spine */
#define COMP_SPINE_YFORK_MIN_TICKS      45U     /* 0.45s min spine run (NEVER misses Y_AB/Y_CD even at high speed!) */
#define COMP_SPINE_YFORK_MAX_TICKS      900U    /* 9.0s safety cap */
#define COMP_YFORK_ALLWHITE_FALLBACK    14U     /* 140ms continuous all-white fallback */
#define COMP_YFORK_VERIFY_CAP_TICKS     50U     /* 500ms verify window: must see 30ms all-white or abort back to spine */
#define COMP_YFORK_EXTRA_WHITE_TICKS    28U     /* ~6.0cm extra crawl @ PWM=52 so axle centers cleanly on Y_AB/Y_CD */
#define COMP_TURN60_SPIN_PWM            66      /* Initial 60-deg spin PWM (breaks 4WD + iron-plate skid-steer friction) */
#define COMP_TURN60_SEARCH_PWM          58      /* Closed-loop branch capture PWM (above 4WD skid-steer stiction!) */
#define COMP_TURN60_MIN_TICKS           12U     /* 120ms min spin before arming center X4/X5 branch capture */
#define COMP_TURN60_SLOW_TICKS          18U     /* Switch from 66 -> 58 PWM after 180ms for crisp line lock */
#define COMP_TURN60_BOOST_TICKS         80U     /* 0.80s anti-stall torque boost back to SPIN_PWM on low battery */
#define COMP_TURN60_MAX_TICKS           180U    /* 1.8s safety timeout */
#define COMP_BRANCH_STOPBAR_BLANK_TICKS 30U     /* 300ms blanking after Y-fork turn before arming stop-bar */
#define COMP_STOPBAR_MIN_CNT            6U      /* Front 8-IR >=6 black OR >=4 spanning BOTH L (X1~X3) & R (X6~X8) */

/* ---- Tasks 3/4/5 Final A/B/C/D Zone Entry (Independent of Task 1 E-zone depth!) ----
 * Strategy (same clean straight method as Task 1):
 *   Front 8-IR scans stop-bar -> Full stop 300ms -> Simultaneous pure-straight launch (56/56 + TRIM) ->
 *   Passive Rear 4-IR scans stop-bar -> Pure-straight extra ~3cm (COMP_ZONE_POST_REAR_TICKS, live VOL+/VOL-!) -> Stop/Unload!
 */
#define COMP_ZONE_POST_REAR_TICKS       20U     /* ~3.0cm @ PWM=56 after Rear 4-IR hits stop-bar (live VOL+/VOL- +/-5, 0..95) */
#define COMP_T3_PARK_TIMEOUT_TICKS      280U    /* 2.8s safety cap preventing red-wall hit (never stops early on low bat) */

/* ---- Electromagnet Pickup & Unload Timings ---- */
#define COMP_START_PICK_ADV_TICKS       55U     /* Start S: advance ~11-12cm at PWM=48 so magnet aligns over Card 1 */
#define COMP_MAG_PRE_BRAKE_TICKS        15U     /* 150ms brake/energize settle (staggered current!) */
#define COMP_MAG_HOLD_TICKS             70U     /* 700ms stationary lock wait after Start S magnet ON */
#define COMP_UNLOAD_REAR_MIN_TICKS      30U     /* 300ms min straight before arming Rear 4-IR (blanks Y-fork behind car!) */
#define COMP_UNLOAD_TIMEOUT_TICKS       280U    /* 2.8s safety cap during unload entry */
#define COMP_DROP_SETTLE_TICKS          60U     /* 600ms stationary wait after magnet OFF */
#define COMP_ADV1_DROP_BACKOFF_TICKS    0U      /* Optional reverse after Adv 1 drop (0=stay parked) */

/* ---- Camera & UI Timings ---- */
#define COMP_CAM_TIMEOUT_TICKS          1400U   /* 14.0s (< 15s official Basic 2 limit) */
#define COMP_LETTER_ANNOUNCE_MIN_TICKS  50U     /* Min 0.5s display pause after recognition */
#define COMP_BRAKE_SETTLE_TICKS         20U     /* 200ms brake pause between direction reversals */

typedef enum
{
	COMP_TASK_1_E_PARK        = 1,  /* Basic 1: S -> E parking */
	COMP_TASK_2_RECOGNIZE     = 2,  /* Basic 2: S recognize A/B/C/D + unified signal */
	COMP_TASK_3_GOTO_ABCD     = 3,  /* Basic 3: S recognize -> route to A/B/C/D & park */
	COMP_TASK_4_ADV1_DELIVER  = 4,  /* Adv 1  : S recognize -> pickup -> deliver -> unload */
	COMP_TASK_5_ADV2_TRANSFER = 5   /* Adv 2  : S -> Zone 1 -> scan/pick Card 2 -> turn -> Zone 2 -> unload */
} CompTask_t;

/* Route plan from Start S to a target zone A/B/C/D */
typedef struct
{
	int8_t      tmain_turn_dir;     /* -1 = Turn LEFT (to Y_AB), +1 = Turn RIGHT (to Y_CD) */
	TrackBias_t yfork_bias;         /* TRACK_BIAS_LEFT (B/D) or TRACK_BIAS_RIGHT (A/C) */
} CompStartRoute_t;

/* Route planning query helpers (pure logic, also easy to log/verify) */
uint8_t Comp_PlanFromStart(CamLetter_t dst, CompStartRoute_t *plan);

/* Main application entry for APP_MODE_COMPETITION */
void Competition_Run(void);

#endif
