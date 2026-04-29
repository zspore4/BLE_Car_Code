#ifndef __TASK_STEPPER_H__
#define __TASK_STEPPER_H__

#include "main.h"
#include "ece453_pins.h"

//#include "FreeRTOS.h"
//#include "queue.h"

/* ---- DRV8424PWPR control pins (from board pin map) ---- */

#define PIN_M0          MOD_0_PIN_IO_0
#define PIN_M1          MOD_0_PIN_IO_1

#define PIN_STEP        P10_0
#define PIN_DIR         P10_1
#define PIN_ENABLE      P10_3         /* DRV8424 ENABLE (active-high enable) */
#define PIN_NSLEEP      P10_2         /* DRV8424 nSLEEP (active-low sleep)  */

/* Message types sent to the stepper task */
typedef enum
{
    STEPPER_CMD_OFF = 0,
    STEPPER_CMD_ON,
    STEPPER_CMD_SLEEP,
    STEPPER_CMD_WAKE,
    STEPPER_CMD_STOP,
    STEPPER_CMD_MOVE,     /* fw/rev with N steps */
    STEPPER_CMD_MOVE_ABS, /* move to absolute step position */
    STEPPER_CMD_MODE,     /* set microstep mode */
    STEPPER_CMD_STATUS    /* request status print (optional) */
} stepper_message_type_t;

/* Microstep modes supported by DRV8424 via M0/M1 GPIO control.
 * DRV8424 Table 7-3 (modes achievable with pure GPIO drive):
 *   M0=0,    M1=0    -> Full step (100% current)
 *   M0=1,    M1=0    -> Non-circular 1/2 step
 *   M0=Hi-Z, M1=0    -> 1/2 step
 *   M0=0,    M1=1    -> 1/4 step
 *   M0=1,    M1=1    -> 1/8 step
 *   M0=Hi-Z, M1=1    -> 1/16 step
 * (1/32 and finer require Hi-Z on M1 which conflicts with GPIO-only control)
 */
typedef enum
{
    STEPPER_MODE_FULL_100 = 0,   /* M0=0,    M1=0 */
    STEPPER_MODE_HALF,           /* M0=Hi-Z, M1=0 */
    STEPPER_MODE_HALF_NC,        /* M0=1,    M1=0 (non-circular half step) */
    STEPPER_MODE_QUARTER,        /* M0=0,    M1=1 */
    STEPPER_MODE_EIGHTH,         /* M0=1,    M1=1 */
    STEPPER_MODE_SIXTEENTH       /* M0=Hi-Z, M1=1 */
} stepper_mode_t;

typedef struct
{
    stepper_message_type_t type;
    int32_t steps;              /* used by MOVE: number of steps (positive count) */
    uint8_t dir;                /* 1 = forward, 0 = reverse (used by MOVE) */
    uint32_t period_ms;         /* STEP pulse period in ms (full cycle). */
    stepper_mode_t mode;        /* used by MODE */
} stepper_msg_t;

extern QueueHandle_t q_stepper;

void task_stepper_init(void);

#endif
