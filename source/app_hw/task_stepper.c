/**
 * @file task_stepper.c
 * @author Zerind Spore
 * @brief DRV8428 Stepper Task + FreeRTOS CLI interface
 *
 * Uses STEP/DIR + EN/ + SLEEP_N and M0/M1 for basic microstepping modes.
 *
 * CLI examples:
 *   stepper on
 *   stepper off
 *   stepper sleep
 *   stepper wake
 *   stepper mode full
 *   stepper mode half
 *   stepper fw <steps> <optional step rate>
 *   ex. stepper fw 200 5      <-- 200 steps, 5 ms period (200 Hz step rate)
 *   stepper rev <steps> <optional step rate>
 *   ex. stepper rev 100       <-- 100 steps, default period
 *   stepper stop
 *   stepper status            <-- prints current state (enabled/sleeping/dir/mode/steps remaining)    
 */
//
//

#include "task_stepper.h"
#include "task_steer_pot.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <stdint.h>

//#include "FreeRTOS.h"
//#include "task.h"
//#include "timers.h"
//#include "queue.h"

#include "FreeRTOS_CLI.h"

#include "cyhal_gpio.h"
//
/******************************************************************************/
// Tuning defaults
/******************************************************************************/
#define STEPPER_QUEUE_LEN          (4u)
#define STEPPER_DEFAULT_PERIOD_MS  (10u)   /* 10 ms per full step pulse cycle -> 100 steps/sec */
#define STEPPER_MIN_PERIOD_MS      (2u)    /* soft limit*/

#define STEPPER_STEP_PIN_IDLE      (0u)

/******************************************************************************/
// Globals
/******************************************************************************/
QueueHandle_t q_stepper = NULL;
static TimerHandle_t stepper_timer = NULL;

/* Stepper runtime state (touched by timer + task) */
static volatile int32_t g_steps_remaining = 0;
static volatile int32_t g_current_position = 0;       /* 0 = center */
static volatile uint8_t g_dir = 1;            /* 1=fw, 0=rev */
static volatile uint8_t g_enabled = 0;        /* outputs enabled */
static volatile uint8_t g_sleeping = 0;       /* sleeping */
static volatile stepper_mode_t g_mode = STEPPER_MODE_FULL_100;

static volatile uint8_t g_step_pin_state = STEPPER_STEP_PIN_IDLE;

/******************************************************************************/
// Forward decls
/******************************************************************************/
static void timer_callback_stepper(TimerHandle_t xTimer);
static void task_stepper(void *param);
static BaseType_t cli_handler_stepper(char *pcWriteBuffer,
                                      size_t xWriteBufferLen,
                                      const char *pcCommandString);

static void drv8428_apply_enable(uint8_t enable);
static void drv8428_apply_sleep(uint8_t sleep);
static void drv8428_apply_dir(uint8_t dir_fw);
static void drv8428_apply_mode(stepper_mode_t mode);

static uint32_t clamp_period_ms(uint32_t p);
static int32_t parse_i32_param(const char *p, BaseType_t len, BaseType_t *ok);
static uint32_t parse_u32_param(const char *p, BaseType_t len, BaseType_t *ok);
static int str_eq_n(const char *a, const char *b, BaseType_t n);

static BaseType_t cli_handler_stepper_help(char *pcWriteBuffer,
                                           size_t xWriteBufferLen,
                                           const char *pcCommandString);

static const CLI_Command_Definition_t xStepperHelp =
{
    "stepper_help",
    "",
    cli_handler_stepper_help,
    0
};


/******************************************************************************/
// CLI command definition
/******************************************************************************/
static const CLI_Command_Definition_t xStepper =
{
    "stepper",
    "\r\nstepper:\r\n  Type 'stepper_help' for full usage.\r\n\r\n",
    cli_handler_stepper,
    -1
};

/******************************************************************************/
// Timer callback: generates STEP pulses and counts rising edges as "a step"
/******************************************************************************/
static void timer_callback_stepper(TimerHandle_t xTimer)
{
    (void)xTimer;

    /* If not enabled or sleeping or nothing to do: keep STEP low and stop timer */
    if (!g_enabled || g_sleeping || (g_steps_remaining <= 0))
    {
        g_step_pin_state = STEPPER_STEP_PIN_IDLE;
        cyhal_gpio_write(PIN_STEP, g_step_pin_state);

        /* Stop timer safely from timer context */
        (void)xTimerStop(stepper_timer, 0);
        return;
    }

    /* Toggle STEP pin */
    g_step_pin_state ^= 1u;
    cyhal_gpio_write(PIN_STEP, g_step_pin_state);

    /* Count a step on rising edge only */
    if (g_step_pin_state == 1u)
    {
        /* Track absolute position (1=fw/right, 0=rev/left) */
        if (g_dir == 1) {
            g_current_position++;
        } else {
            g_current_position--;
        }

        /* Check software bounds (-25 left, +25 right) */
        if (g_dir == 1 && g_current_position >= 25) {
            g_steps_remaining = 0;
            g_current_position = 25;
        } else if (g_dir == 0 && g_current_position <= -25) {
            g_steps_remaining = 0;
            g_current_position = -25;
        } else {
            g_steps_remaining--;
        }

        if (g_steps_remaining <= 0)
        {
            /* Ensure STEP goes low at end */
            g_step_pin_state = STEPPER_STEP_PIN_IDLE;
            cyhal_gpio_write(PIN_STEP, g_step_pin_state);
            (void)xTimerStop(stepper_timer, 0);
        }
    }
}

/******************************************************************************/
// Stepper task: receives messages and updates state/timer
/******************************************************************************/
static void task_stepper(void *param)
{
    (void)param;

    stepper_msg_t msg;

    for (;;)
    {
        if (xQueueReceive(q_stepper, &msg, portMAX_DELAY) != pdTRUE)
        {
            continue;
        }

        switch (msg.type)
        {
            case STEPPER_CMD_OFF:
                /* Disable outputs, stop motion */
                g_steps_remaining = 0;
                (void)xTimerStop(stepper_timer, portMAX_DELAY);
                drv8428_apply_enable(0);
                break;

            case STEPPER_CMD_ON:
                drv8428_apply_sleep(0);   /* wake if needed */
                drv8428_apply_enable(1);
                break;

            case STEPPER_CMD_SLEEP:
                /* Put driver to sleep (also stops) */
                g_steps_remaining = 0;
                (void)xTimerStop(stepper_timer, portMAX_DELAY);
                drv8428_apply_sleep(1);
                break;

            case STEPPER_CMD_WAKE:
                drv8428_apply_sleep(0);
                break;

            case STEPPER_CMD_STOP:
                g_steps_remaining = 0;
                (void)xTimerStop(stepper_timer, portMAX_DELAY);
                g_step_pin_state = STEPPER_STEP_PIN_IDLE;
                cyhal_gpio_write(PIN_STEP, g_step_pin_state);
                break;

            case STEPPER_CMD_MODE:
                drv8428_apply_mode(msg.mode);
                break;

            case STEPPER_CMD_MOVE:
            {
                /* Must be awake + enabled to move */
                drv8428_apply_sleep(0);
                drv8428_apply_enable(1);
                drv8428_apply_dir(msg.dir);

                g_steps_remaining = (msg.steps > 0) ? msg.steps : 0;

                if (steer_pot_limits_enabled()) {
                    if (msg.dir == 0 && steer_pot_at_min()) {
                        g_steps_remaining = 0;
                    } else if (msg.dir == 1 && steer_pot_at_max()) {
                        g_steps_remaining = 0;
                    }
                }

                /* Pre-check software bounds: don't move if we are already at or past the limit */
                if (msg.dir == 1 && g_current_position >= 25) {
                    g_steps_remaining = 0;
                } else if (msg.dir == 0 && g_current_position <= -25) {
                    g_steps_remaining = 0;
                }

                if (g_steps_remaining > 0) {
                    /* Set timer tick = half-period so STEP toggles high/low */
                    uint32_t per = clamp_period_ms(msg.period_ms);
                    TickType_t half = pdMS_TO_TICKS((per + 1u) / 2u);
                    if (half == 0) half = 1;

                    /* Ensure STEP low at start */
                    g_step_pin_state = STEPPER_STEP_PIN_IDLE;
                    cyhal_gpio_write(PIN_STEP, g_step_pin_state);

                    (void)xTimerChangePeriod(stepper_timer, half, portMAX_DELAY);
                    (void)xTimerStart(stepper_timer, portMAX_DELAY);
                } else {
                    /* Immediately ensure STEP is low without starting timer */
                    g_step_pin_state = STEPPER_STEP_PIN_IDLE;
                    cyhal_gpio_write(PIN_STEP, g_step_pin_state);
                }
            }
            break;

            case STEPPER_CMD_STATUS:
            default:
                /* nothing (status is handled in CLI to keep printing simple) */
                break;
        }
    }
}

/******************************************************************************/
// CLI handler: parses "stepper ..." and sends messages to the queue
/******************************************************************************/
static BaseType_t cli_handler_stepper(char *pcWriteBuffer,
                                      size_t xWriteBufferLen,
                                      const char *pcCommandString)
{
    BaseType_t xReturn = pdFALSE;
    BaseType_t len1 = 0, len2 = 0, len3 = 0;
    const char *p1 = FreeRTOS_CLIGetParameter(pcCommandString, 1, &len1);

    memset(pcWriteBuffer, 0, xWriteBufferLen);

    if (p1 == NULL || len1 == 0)
    {
        snprintf(pcWriteBuffer, xWriteBufferLen, "Error: missing subcommand. Try: stepper status\r\n");
        return pdFALSE;
    }

    /* Helper to enqueue a message */
    stepper_msg_t msg;
    memset(&msg, 0, sizeof(msg));

    /* --- on/off/sleep/wake/stop/status --- */
    if (str_eq_n(p1, "on", len1))
    {
        msg.type = STEPPER_CMD_ON;
        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);
        snprintf(pcWriteBuffer, xWriteBufferLen, "OK: outputs enabled\r\n");
        return pdFALSE;
    }
    if (str_eq_n(p1, "off", len1))
    {
        msg.type = STEPPER_CMD_OFF;
        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);
        snprintf(pcWriteBuffer, xWriteBufferLen, "OK: outputs disabled\r\n");
        return pdFALSE;
    }
    if (str_eq_n(p1, "sleep", len1))
    {
        msg.type = STEPPER_CMD_SLEEP;
        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);
        snprintf(pcWriteBuffer, xWriteBufferLen, "OK: sleeping\r\n");
        return pdFALSE;
    }
    if (str_eq_n(p1, "wake", len1))
    {
        msg.type = STEPPER_CMD_WAKE;
        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);
        snprintf(pcWriteBuffer, xWriteBufferLen, "OK: awake\r\n");
        return pdFALSE;
    }
    if (str_eq_n(p1, "stop", len1))
    {
        msg.type = STEPPER_CMD_STOP;
        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);
        snprintf(pcWriteBuffer, xWriteBufferLen, "OK: motion stopped\r\n");
        return pdFALSE;
    }
    if (str_eq_n(p1, "status", len1))
    {
        /* Read volatile state directly */
        const char *mode_str =
            (g_mode == STEPPER_MODE_FULL_100) ? "full" :
            (g_mode == STEPPER_MODE_HALF) ? "half" :
            (g_mode == STEPPER_MODE_HALF_NC) ? "half_nc" :
            (g_mode == STEPPER_MODE_QUARTER) ? "quarter" : "eighth";

        snprintf(pcWriteBuffer, xWriteBufferLen,
                 "enabled=%u sleep=%u dir=%s remaining=%ld mode=%s pos=%ld\r\n",
                 (unsigned)g_enabled,
                 (unsigned)g_sleeping,
                 g_dir ? "fw" : "rev",
                 (long)g_steps_remaining,
                 mode_str,
                 (long)g_current_position);
        return pdFALSE;
    }

    /* --- mode <...> --- */
    if (str_eq_n(p1, "mode", len1))
    {
        BaseType_t ok = pdTRUE;
        const char *p2 = FreeRTOS_CLIGetParameter(pcCommandString, 2, &len2);
        if (p2 == NULL || len2 == 0)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: stepper mode <full|half|half_nc|quarter|eighth>\r\n");
            return pdFALSE;
        }

        if (str_eq_n(p2, "full", len2))        msg.mode = STEPPER_MODE_FULL_100;
        else if (str_eq_n(p2, "half", len2))   msg.mode = STEPPER_MODE_HALF;
        else if (str_eq_n(p2, "half_nc", len2))msg.mode = STEPPER_MODE_HALF_NC;
        else if (str_eq_n(p2, "quarter", len2))msg.mode = STEPPER_MODE_QUARTER;
        else if (str_eq_n(p2, "eighth", len2)) msg.mode = STEPPER_MODE_EIGHTH;
        else ok = pdFALSE;

        if (!ok)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: unknown mode\r\n");
            return pdFALSE;
        }

        msg.type = STEPPER_CMD_MODE;
        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);
        snprintf(pcWriteBuffer, xWriteBufferLen, "OK: mode set\r\n");
        return pdFALSE;
    }

    /* --- fw / rev <steps> [period_ms] --- */
    if (str_eq_n(p1, "fw", len1) || str_eq_n(p1, "rev", len1))
    {
        const uint8_t dir_fw = str_eq_n(p1, "fw", len1) ? 1u : 0u;

        const char *p2 = FreeRTOS_CLIGetParameter(pcCommandString, 2, &len2);
        if (p2 == NULL || len2 == 0)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: stepper %s <steps> [period_ms]\r\n",
                     dir_fw ? "fw" : "rev");
            return pdFALSE;
        }

        BaseType_t ok_steps = pdTRUE;
        int32_t steps = parse_i32_param(p2, len2, &ok_steps);
        if (!ok_steps || steps <= 0)
        {
            snprintf(pcWriteBuffer, xWriteBufferLen, "Error: steps must be positive integer\r\n");
            return pdFALSE;
        }

        uint32_t period_ms = STEPPER_DEFAULT_PERIOD_MS;

        const char *p3 = FreeRTOS_CLIGetParameter(pcCommandString, 3, &len3);
        if (p3 != NULL && len3 > 0)
        {
            BaseType_t ok_p = pdTRUE;
            period_ms = parse_u32_param(p3, len3, &ok_p);
            if (!ok_p || period_ms == 0)
            {
                snprintf(pcWriteBuffer, xWriteBufferLen, "Error: period_ms must be positive integer\r\n");
                return pdFALSE;
            }
        }

        msg.type = STEPPER_CMD_MOVE;
        msg.steps = steps;
        msg.dir = dir_fw;
        msg.period_ms = period_ms;

        xQueueSendToBack(q_stepper, &msg, portMAX_DELAY);

        snprintf(pcWriteBuffer, xWriteBufferLen,
                 "OK: %s %ld steps, period=%lu ms\r\n",
                 dir_fw ? "fw" : "rev", (long)steps, (unsigned long)clamp_period_ms(period_ms));
        return pdFALSE;
    }

    snprintf(pcWriteBuffer, xWriteBufferLen, "Error: unknown subcommand. Try: stepper status\r\n");
    return xReturn;
}

/******************************************************************************/
// Public init
/******************************************************************************/
void task_stepper_init(void)
{
    cy_rslt_t rslt;

    /* Configure pins */
    rslt = cyhal_gpio_configure(PIN_STEP, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    rslt = cyhal_gpio_configure(PIN_DIR, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    rslt = cyhal_gpio_configure(PIN_EN_N, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    rslt = cyhal_gpio_configure(PIN_SLEEP_N, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    /* M0/M1 as outputs by default (we’ll switch M0 to Hi-Z for half-step mode) */
    rslt = cyhal_gpio_configure(PIN_M0, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    rslt = cyhal_gpio_configure(PIN_M1, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    FreeRTOS_CLIRegisterCommand(&xStepperHelp);

    /* Default pin states */
    cyhal_gpio_write(PIN_STEP, 0);
    cyhal_gpio_write(PIN_DIR,  0);

    /* Start asleep+disabled safe state */
    cyhal_gpio_write(PIN_EN_N, 1);     /* EN/ high => disabled */
    cyhal_gpio_write(PIN_SLEEP_N, 0);  /* SLEEP low => sleep */

    g_enabled = 0;
    g_sleeping = 1;
    g_dir = 1;
    g_steps_remaining = 0;
    g_current_position = 0; /* Centered */
    g_mode = STEPPER_MODE_FULL_100;

    /* Create queue */
    q_stepper = xQueueCreate(STEPPER_QUEUE_LEN, sizeof(stepper_msg_t));
    configASSERT(q_stepper != NULL);

    /* Register CLI command */
    FreeRTOS_CLIRegisterCommand(&xStepper);

    /* Create timer (period changed when moves are commanded) */
    stepper_timer = xTimerCreate("StepperTmr",
                                 pdMS_TO_TICKS((STEPPER_DEFAULT_PERIOD_MS + 1u) / 2u),
                                 pdTRUE,
                                 NULL,
                                 timer_callback_stepper);
    configASSERT(stepper_timer != NULL);

    /* Create task */
    xTaskCreate(task_stepper,
                "Task_Stepper",
                configMINIMAL_STACK_SIZE,
                NULL,
                configMAX_PRIORITIES - 6,
                NULL);
}

/******************************************************************************/
// Low-level driver helpers
/******************************************************************************/
static void drv8428_apply_enable(uint8_t enable)
{
    /* EN/ is active-low:
       enable=1 -> drive EN/ high? NO: enable outputs => EN/ must be HIGH per your snippet?
       Datasheet text you pasted: "Logic low to disable device outputs; logic high to enable."
       So EN/ is *not* active-low enable; it’s EN/ naming but acts high=enable, low=disable.
       We'll follow that: 1=enable, 0=disable.
    */
    cyhal_gpio_write(PIN_EN_N, enable ? 1u : 0u);
    g_enabled = enable ? 1u : 0u;
}

static void drv8428_apply_sleep(uint8_t sleep)
{
    /* SLEEP_N: low = sleep, high = awake */
    cyhal_gpio_write(PIN_SLEEP_N, sleep ? 0u : 1u);
    g_sleeping = sleep ? 1u : 0u;
}

static void drv8428_apply_dir(uint8_t dir_fw)
{
    cyhal_gpio_write(PIN_DIR, dir_fw ? 1u : 0u);
    g_dir = dir_fw ? 1u : 0u;
}

static void drv8428_apply_mode(stepper_mode_t mode)
{
    /* Implements the GPIO-achievable modes from the table you screenshoted:
       - FULL_100:  M0=0,    M1=0
       - HALF:      M0=Hi-Z, M1=0
       - HALF_NC:   M0=1,    M1=0
       - QUARTER:   M0=0,    M1=1
       - EIGHTH:    M0=1,    M1=1
    */

    /* Default M1 is output always */
    (void)cyhal_gpio_configure(PIN_M1, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);

    switch (mode)
    {
        case STEPPER_MODE_FULL_100:
            (void)cyhal_gpio_configure(PIN_M0, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
            cyhal_gpio_write(PIN_M0, 0);
            cyhal_gpio_write(PIN_M1, 0);
            break;

        case STEPPER_MODE_HALF:
            /* Hi-Z M0 => input (let internal pulldown define) */
            (void)cyhal_gpio_configure(PIN_M0, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_NONE);
            cyhal_gpio_write(PIN_M1, 0);
            break;

        case STEPPER_MODE_HALF_NC:
            (void)cyhal_gpio_configure(PIN_M0, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
            cyhal_gpio_write(PIN_M0, 1);
            cyhal_gpio_write(PIN_M1, 0);
            break;

        case STEPPER_MODE_QUARTER:
            (void)cyhal_gpio_configure(PIN_M0, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
            cyhal_gpio_write(PIN_M0, 0);
            cyhal_gpio_write(PIN_M1, 1);
            break;

        case STEPPER_MODE_EIGHTH:
        default:
            (void)cyhal_gpio_configure(PIN_M0, CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
            cyhal_gpio_write(PIN_M0, 1);
            cyhal_gpio_write(PIN_M1, 1);
            break;
    }

    g_mode = mode;
}

/******************************************************************************/
// Utilities
/******************************************************************************/
static uint32_t clamp_period_ms(uint32_t p)
{
    if (p < STEPPER_MIN_PERIOD_MS) return STEPPER_MIN_PERIOD_MS;
    return p;
}

static int str_eq_n(const char *a, const char *b, BaseType_t n)
{
    /* Compare a[0..n-1] to b (full string), and require b ends at n */
    return (strncmp(a, b, (size_t)n) == 0) && (b[n] == '\0');
}

static int32_t parse_i32_param(const char *p, BaseType_t len, BaseType_t *ok)
{
    char tmp[24];
    if (len <= 0 || len >= (BaseType_t)sizeof(tmp))
    {
        *ok = pdFALSE;
        return 0;
    }
    memcpy(tmp, p, (size_t)len);
    tmp[len] = '\0';

    char *endptr = NULL;
    long v = strtol(tmp, &endptr, 10);
    if (endptr == tmp || *endptr != '\0')
    {
        *ok = pdFALSE;
        return 0;
    }
    *ok = pdTRUE;
    return (int32_t)v;
}

static uint32_t parse_u32_param(const char *p, BaseType_t len, BaseType_t *ok)
{
    BaseType_t ok_i = pdTRUE;
    int32_t v = parse_i32_param(p, len, &ok_i);
    if (!ok_i || v < 0)
    {
        *ok = pdFALSE;
        return 0;
    }
    *ok = pdTRUE;
    return (uint32_t)v;
}


static BaseType_t cli_handler_stepper_help(char *pcWriteBuffer,
                                           size_t xWriteBufferLen,
                                           const char *pcCommandString)
{
    (void)pcCommandString;
    configASSERT(pcWriteBuffer);

    static uint8_t page = 0;
    memset(pcWriteBuffer, 0, xWriteBufferLen);

    switch (page)
    {
        /* --- Header split --- */
        case 0:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "\r\nSTEPPER HELP (DRV8428)\r\n");
            page++; return pdTRUE;

        case 1:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "Use: stepper <cmd> ...\r\n");
            page++; return pdTRUE;

        case 2:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "Tip: type 'stepper status'\r\n");
            page++; return pdTRUE;

        /* --- Power / state --- */
        case 3:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "\r\nPower/state:\r\n");
            page++; return pdTRUE;

        case 4:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper on     (enable)\r\n");
            page++; return pdTRUE;

        case 5:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper off    (disable)\r\n");
            page++; return pdTRUE;

        case 6:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper sleep  (low power)\r\n");
            page++; return pdTRUE;

        case 7:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper wake   (exit sleep)\r\n");
            page++; return pdTRUE;

        case 8:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper stop   (halt motion)\r\n");
            page++; return pdTRUE;

        case 9:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper status (print state)\r\n");
            page++; return pdTRUE;

        /* --- Motion basics --- */
        case 10:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "\r\nMotion:\r\n");
            page++; return pdTRUE;

        case 11:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper fw  <steps> [ms]\r\n");
            page++; return pdTRUE;

        case 12:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper rev <steps> [ms]\r\n");
            page++; return pdTRUE;

        case 13:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  <steps> = number of pulses\r\n");
            page++; return pdTRUE;

        case 14:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  [ms] = pulse period (smaller=faster)\r\n");
            page++; return pdTRUE;

        case 15:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "Examples:\r\n");
            page++; return pdTRUE;

        case 16:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper fw 200\r\n");
            page++; return pdTRUE;

        case 17:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper rev 100 5\r\n");
            page++; return pdTRUE;

        /* --- Microstepping --- */
        case 18:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "\r\nMicrostepping:\r\n");
            page++; return pdTRUE;

        case 19:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper mode <mode>\r\n");
            page++; return pdTRUE;

        case 20:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "Modes:\r\n");
            page++; return pdTRUE;

        case 21:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  full | half | half_nc\r\n");
            page++; return pdTRUE;

        case 22:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  quarter | eighth\r\n");
            page++; return pdTRUE;

        case 23:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "Meaning: smaller step per pulse\r\n");
            page++; return pdTRUE;

        case 24:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "200-step motor pulses/rev:\r\n");
            page++; return pdTRUE;

        case 25:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     " full=200 half=400 qtr=800 8th=1600\r\n");
            page++; return pdTRUE;

        /* --- Suggested workflow --- */
        case 26:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "\r\nWorkflow:\r\n");
            page++; return pdTRUE;

        case 27:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper wake\r\n");
            page++; return pdTRUE;

        case 28:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper on\r\n");
            page++; return pdTRUE;

        case 29:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper mode eighth\r\n");
            page++; return pdTRUE;

        default:
            snprintf(pcWriteBuffer, xWriteBufferLen,
                     "  stepper fw 1600 5\r\n\r\n");
            page = 0;
            return pdFALSE;
    }
}

