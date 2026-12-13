#ifndef TASK5_CONFIG_H
#define TASK5_CONFIG_H

/* Local calibration for the restored Task 5 firmware (D5530834). */

/* Adv Task 2 (Task 5) rule mode:
 *   0 (Official PDF Rule - DEFAULT): Car drives EMPTY from Start S to Zone 1,
 *      stops at Zone 1 stop-bar to recognize Card 2, advances to pick up Card 2,
 *      reverses to Y-fork, turns 120 deg onto spine, transfers to Zone 2 & drops.
 *   1 (Dual-Plate Optional Mode): Also picks up Plate 1 at Start S; at Zone 1,
 *      FIRST scans Card 2 at stop-bar, advances slightly to drop Plate 1, advances
 *      further to pick up Card 2, then reverses to Y-fork & transfers to Zone 2.
 */
#define T5_CARRY_FIRST_PLATE     0

/* Adv Task 2 adjacent-zone policy:
 *   0 (Official PDF Rule - DEFAULT): Reject adjacent Zone 2 (A<->B, C<->D) as camera misread.
 *   1 (Full-Map Any-to-Any Mode): Also allow direct sibling transfers (A<->B, C<->D) via Y-fork 120-deg turn!
 */
#define T5_ALLOW_ADJACENT        0

/* Adv Task 2 (Task 5) U-turn strategy at Zone 1:
 *   1 (T5_TURN_SIBLING_KTURN - DEFAULT, RECOMMENDED!):
 *     Reverse from Zone 1, steer the tail into the sibling branch at the first
 *     rear widening, then reacquire the line before looking for the sibling bar.
 *     Drive forward out of the sibling across the fork onto the main spine.
 *   0 (T5_TURN_YFORK_SPIN120 - Fallback):
 *     Rear 4-IR reverses to Y_AB/Y_CD center and performs 120-deg closed-loop in-place spin.
 */
#define T5_TURN_YFORK_SPIN120    0
#define T5_TURN_SIBLING_KTURN    1
#define T5_TURN_MODE             T5_TURN_SIBLING_KTURN

/* IR Remote (PA8) runtime lock policy:
 *   0 (Debug Mode - DEFAULT): Allows wireless E-STOP (0 / NEXT / PLAY) and live A-D scan inject while running.
 *   1 (Strict Contest Mode) : Disables EXTI8 IR reception once mission starts to block venue stray IR light.
 */
#define T5_IR_LOCK_ON_RUN             0

/* =========================================================================
 * Real-Map Calibration Parameters (10ms per tick; tune on actual floor/battery)
 * Approximate cruise speed at PWM=50 is ~20~24 cm/s (~2.2 mm/tick).
 * ========================================================================= */

/* ---- Dynamic Speed Profile (Fast on straights, precision-slow at forks/bars) ---- */
#define T5_CRUISE_PWM                      64       /* Empty straightaway cruise PWM (fast S-curve) */
#define T5_CRUISE_CORNER_PWM               44       /* Empty sharp-corner PWM (180-deg hairpin grip) */
#define T5_CARRY_PWM                       58       /* Carrying iron plate straightaway PWM */
#define T5_CARRY_CORNER_PWM                40       /* Carrying iron plate sharp-corner PWM */
#define T5_SPINE_FAST_PWM                  58       /* Spine brisk departure after T_main 90-deg turn */
#define T5_SPINE_FAST_CORNER_PWM      42
#define T5_SPINE_CARRY_FAST_PWM       54
#define T5_SPINE_CARRY_CORNER_PWM     38
#define T5_SPINE_YFORK_PWM                 48       /* Precision slow approach entering Y_AB / Y_CD */
#define T5_SPINE_YFORK_CORNER_PWM     38
#define T5_SPINE_CARRY_YFORK_PWM      46
#define T5_SPINE_CARRY_YFORK_COR_PWM  36
#define T5_BRANCH_PWM                      52       /* Branch approach to stop-bar (empty) */
#define T5_BRANCH_CORNER_PWM          40
#define T5_BRANCH_CARRY_PWM                46       /* Branch approach to stop-bar (carrying) */
#define T5_BRANCH_CARRY_CORNER_PWM    36
#define T5_KTURN_EXIT_PWM                  44       /* Smooth 60-deg K-turn exit out of sibling onto spine */
#define T5_KTURN_EXIT_CORNER_PWM      35
#define T5_CROSS_TMAIN_PWM                 48       /* Controlled speed leaves room to arm the destination-Y detector */
#define T5_CROSS_TMAIN_CORNER_PWM          38       /* Anti-stiction breakaway launch pulse (solves "car sits still until pushed"!) */
#define T5_LAUNCH_BOOST_TICKS              10U      /* 100ms crisp breakaway kick from standstill */
#define T5_LAUNCH_MIN_PWM                  64       /* Guaranteed above 4WD + L298N static friction! */
#define T5_START_BAR_CLEAR_TICKS           30U      /* 300ms straight clear when starting on Start S bar */

/* Straight / crawl / squaring PWM (trim L/R independently if car drifts slightly straight) */
#define T5_STRAIGHT_PWM_L                  56       /* Cleanly above 4WD+L298N deadzone for target entry */
#define T5_STRAIGHT_PWM_R             56
#define T5_CRAWL_PWM_L                48
#define T5_CRAWL_PWM_R                48
#define T5_PARK_CRAWL_PWM_L                52       /* Above low-PWM deadzone asymmetry during box parking/unload */
#define T5_PARK_CRAWL_PWM_R           52

#define T5_STOP_PAUSE_TICKS                30U      /* 300ms full dead-stop on T_main before simultaneous straight launch */

/* ---- T_main 90-deg Turn (first leg) ---- */
#define T5_TMAIN_MIN_TICKS                 450U     /* 4.5s blanking clears Start S & 180-deg hairpin at higher cruise speed */
#define T5_TMAIN_FRONT_ALL_REQ             7U       /* Require >=7 black (30ms) OR latched all-8 (0xFF) within 100ms */
#define T5_TMAIN_NUDGE_TICKS               60U      /* ~10-12cm forward @ PWM=56 so axle aligns dead-on T_main under deadzone */
#define T5_TURN90_SPIN_PWM                 68       /* High-torque breakaway PWM (never stalls 4WD skid-steer!) */
#define T5_TURN90_SEARCH_PWM               60       /* Closed-loop capture PWM (cleanly above 4WD skid-steer stiction!) */
#define T5_TURN90_MIN_TICKS                18U      /* 180ms min spin + 30ms all-white confirmation before capture */
#define T5_TURN90_BOOST_TICKS              90U      /* 0.90s anti-stall torque boost back to SPIN_PWM on low battery */
#define T5_TURN90_MAX_TICKS                220U     /* 2.2s safety timeout */

/* ---- Spine -> Y-Fork: broad front-IR detection, short confirmation, 60-deg turn ---- */
#define T5_SPINE_SLOWDOWN_TICKS            35U      /* Drop to precision Y-fork approach speed after 0.35s on spine */
#define T5_SPINE_YFORK_MIN_TICKS           45U      /* 0.45s min spine run (NEVER misses Y_AB/Y_CD even at high speed!) */
#define T5_SPINE_YFORK_MAX_TICKS           900U     /* 9.0s safety cap; stop with error if Y was not detected */
#define T5_YFORK_DETECT_MIN_CNT            5U       /* At least 5/8 front sensors see the broad Y-junction marking */
#define T5_YFORK_DETECT_STABLE_TICKS       2U       /* Confirm across 20ms, rejecting single-sample noise */
#define T5_YFORK_SPLIT_MIN_CNT             3U       /* Y legs may appear as two separated sensor clusters */
#define T5_YFORK_SPLIT_MIN_SPAN            5U       /* Split clusters must span at least five sensor positions */
#define T5_YFORK_ALIGN_TICKS               28U      /* ~6cm slow straight alignment after detecting the Y */
#define T5_TURN60_SPIN_PWM                 66       /* Initial 60-deg spin PWM (breaks 4WD + iron-plate skid-steer friction) */
#define T5_TURN60_SEARCH_PWM               58       /* Closed-loop branch capture PWM (above 4WD skid-steer stiction!) */
#define T5_TURN60_MIN_TICKS                12U      /* 120ms min spin before arming center X4/X5 branch capture */
#define T5_TURN60_SLOW_TICKS               18U      /* Switch from 66 -> 58 PWM after 180ms for crisp line lock */
#define T5_TURN60_BOOST_TICKS              80U      /* 0.80s anti-stall torque boost back to SPIN_PWM on low battery */
#define T5_TURN60_MAX_TICKS                180U     /* 1.8s safety timeout */
#define T5_BRANCH_STOPBAR_BLANK_TICKS      30U      /* 300ms blanking after Y-fork turn before arming stop-bar */
#define T5_STOPBAR_MIN_CNT                 6U       /* Front 8-IR >=6 black OR >=4 spanning BOTH L (X1~X3) & R (X6~X8) */

/* ---- Electromagnet Pickup & Unload Timings ---- */
#define T5_START_PICK_ADV_TICKS            55U      /* Start S: advance ~11-12cm at PWM=48 so magnet aligns over Card 1 */
#define T5_MAG_PRE_BRAKE_TICKS             15U      /* 150ms brake/energize settle (staggered current!) */
#define T5_MAG_HOLD_TICKS                  70U      /* 700ms stationary lock wait after Start S magnet ON */
#define T5_UNLOAD_REAR_MIN_TICKS           30U      /* 300ms min straight before arming Rear 4-IR (blanks Y-fork behind car!) */
#define T5_UNLOAD_TIMEOUT_TICKS            280U     /* 2.8s safety cap during unload entry */
#define T5_DROP_SETTLE_TICKS               60U      /* 600ms stationary wait after magnet OFF */
#define T5_DROP_BACKOFF_TICKS              0U       /* Optional reverse after unloading (0=stay parked) */

/* ---- Task 5 (Adv 2): Zone 1 Scan -> Energized Sweep Pickup (Rear4 Guard!) -> K-Turn -> Leg 2 ---- */
#define T5_SCAN_NUDGE_TICKS                0U       /* Extra crawl after Front hits Zone 1 bar before scanning Card 2 */
#define T5_DROP1_ADV_TICKS                 35U      /* (Only when CARRY_FIRST_PLATE==1) drop Plate 1 just past bar */
#define T5_PICK2_MAG_PRE_TICKS             15U      /* 150ms stationary magnet energize BEFORE rolling to sweep Card 2 */
#define T5_PICK2_SWEEP_PWM                 56U      /* Identical left and right PWM, independent of global trim */
#define T5_PICK2_SWEEP_MIN_TICKS           30U      /* 300ms Rear-4 blanking (clears Y-fork behind car during sweep) */
#define T5_PICK2_SWEEP_MAX_TICKS           240U     /* 2.4s guard if the rear bar is never detected */
#define T5_PICK2_HOLD_TICKS                35U      /* 350ms settle after sweep brake before reversing */
#define T5_REV_BAR_BLANK_TICKS             70U      /* (Fallback spin120 mode) reverse blanking */
#define T5_REV_YFORK_MIN_TICKS   90U
#define T5_REV_YFORK_MAX_TICKS   340U
#define T5_YFORK_CENTER_TICKS    46U
#define T5_SPIN120_PWM                64
#define T5_SPIN120_SEARCH_PWM         56
#define T5_SPIN120_MIN_TICKS          22U
#define T5_SPIN120_MAX_TICKS          180U
#define T5_CROSS_TMAIN_MIN_TICKS           50U      /* 0.5s min spine run from Y_1 before arming T_main pulse */
#define T5_CROSS_TMAIN_MAX_TICKS           300U     /* 3.0s fallback switch from T_main bias -> dest Y-fork */

/* ---- Task 5 (Adv 2): Sibling-Stopbar K-Turn Parameters (T5_TURN_SIBLING_KTURN) ---- */
#define T5_KTURN_REV_BAR_BLANK_TICKS       45U      /* 450ms straight-back clearing Zone 1 stop-bar (even if coasted 4.5cm!) */
#define T5_KTURN_REV_CLEAR_TICKS           3U       /* Leave the pickup bar before accepting a new widening */
#define T5_KTURN_REV_YFORK_MIN_TICKS       60U      /* 600ms min reverse before arming Y-fork entry to sibling */
#define T5_KTURN_REV_YFORK_MAX_TICKS       450U     /* Abort if the fork was never detected */
#define T5_KTURN_REV_OUTER_PWM             78       /* Faster reversing wheel, opposite the intended tail direction */
#define T5_KTURN_REV_INNER_PWM             24       /* Slower reversing wheel, on the side of the sibling lane */
#define T5_KTURN_REV_TURN_MIN_TICKS        18U      /* Commit to the reverse arc for at least 180ms */
#define T5_KTURN_REV_LOCK_TICKS            3U       /* Narrow line on X2 and/or X3 for 30ms */
#define T5_KTURN_REV_TURN_MAX_TICKS        140U     /* Abort if the sibling line cannot be acquired */
#define T5_KTURN_SIB_BAR_BLANK_TICKS       35U      /* Follow the new branch for 350ms before arming its bar */
#define T5_KTURN_SIB_BAR_MAX_TICKS         400U     /* 4.0s from branch lock, including the 350ms guard */
#define T5_KTURN_SIB_BRAKE_TICKS           25U      /* 250ms clean stop at sibling stop-bar before switching to forward */
#define T5_KTURN_EXIT_Y_MIN_TICKS          10U      /* 100ms min forward from sibling bar (front IR is ~6cm from Y!) */
#define T5_KTURN_EXIT_Y_MAX_TICKS          260U     /* 2.6s safety cap; stop if the broad Y signature is missing */

/* ---- Camera & UI Timings ---- */
#define T5_CAM_TIMEOUT_TICKS               1400U    /* 14.0s (< 15s official Basic 2 limit) */
#define T5_LETTER_ANNOUNCE_MIN_TICKS       50U      /* Min 0.5s display pause after recognition */
#define T5_BRAKE_SETTLE_TICKS              20U      /* 200ms brake pause between direction reversals */

#endif
