#ifndef __TASK_STEPPER_H__
#define __TASK_STEPPER_H__

#include "main.h"
#include "ece453_pins.h"

//#include "FreeRTOS.h"
//#include "queue.h"

/* ---- DRV8428 control pins (from your board pin map) ---- */


#define PIN_M0          MOD_2_PIN_IO_0            //MOD_0_PIN_IO_0
#define PIN_M1          MOD_2_PIN_IO_1            //MOD_0_PIN_IO_1

#define PIN_STEP        MOD_2_PIN_SPI_MOSI         //MOD_0_PIN_SPI_MOSI
#define PIN_DIR         MOD_2_PIN_SPI_MISO         //MOD_0_PIN_SPI_MISO
#define PIN_EN_N        MOD_2_PIN_SPI_CS_N         //MOD_0_PIN_SPI_CS_N      /* DRV8428 EN/ (active-low enable) */
#define PIN_SLEEP_N     MOD_2_PIN_SPI_SCLK         //MOD_0_PIN_SPI_SCLK     /* DRV8428 SLEEP (active-low sleep) */

/* Message types sent to the stepper task */
typedef enum
{
    STEPPER_CMD_OFF = 0,
    STEPPER_CMD_ON,
    STEPPER_CMD_SLEEP,
    STEPPER_CMD_WAKE,
    STEPPER_CMD_STOP,
    STEPPER_CMD_MOVE,     /* fw/rev with N steps */
    STEPPER_CMD_MODE,     /* set microstep mode */
    STEPPER_CMD_STATUS    /* request status print (optional) */
} stepper_message_type_t;

/* Microstep modes you can do with GPIO-only on DRV8428 table shown */
typedef enum
{
    STEPPER_MODE_FULL_100 = 0,   /* M0=0, M1=0 */
    STEPPER_MODE_HALF,           /* M0=Hi-Z, M1=0 */
    STEPPER_MODE_HALF_NC,        /* M0=1, M1=0 (non-circular half step) */
    STEPPER_MODE_QUARTER,        /* M0=0, M1=1 */
    STEPPER_MODE_EIGHTH          /* M0=1, M1=1 */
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
