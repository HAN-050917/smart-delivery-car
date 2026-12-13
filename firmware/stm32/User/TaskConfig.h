#ifndef __TASK_CONFIG_H
#define __TASK_CONFIG_H

/* =========================================================================
 * Per-Task Folder Configuration (ONLY header that differs across T1~T5!)
 *   COMP_DEFAULT_TASK_ID :
 *     1 = Basic 1 (S -> E Parking)
 *     2 = Basic 2 (Start S Vision Recognition A/B/C/D)
 *     3 = Basic 3 (Recognize -> Route to A/B/C/D & Whole-Car Park)
 *     4 = Adv 1   (Recognize -> Pickup -> Deliver -> Unload Plate)
 *     5 = Adv 2   (2-Leg Non-Adjacent Recognition & Transfer)
 *   APP_MODE_TASK2_TEST :
 *     0 = Full Unified 5-Task Competition Firmware (boots to COMP_DEFAULT_TASK_ID)
 *     1 = Dedicated Task 2 Camera Diagnostic Firmware (TX/RX/RAW + ONCE/AUTO)
 * ========================================================================= */
#ifndef COMP_DEFAULT_TASK_ID
#define COMP_DEFAULT_TASK_ID        1
#endif

#ifndef APP_MODE_TASK2_TEST
#define APP_MODE_TASK2_TEST         0
#endif

#endif
