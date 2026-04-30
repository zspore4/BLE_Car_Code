/**
 * @file task_steer_pot.c
 * @brief Steering potentiometer — closed-loop servo feedback for stepper.
 *
 * Every 20 ms this task:
 *   1. Reads the pot ADC.
 *   2. Converts [STEER_POT_LEFT_RAW .. STEER_POT_RIGHT_RAW] to [-90 .. +90] deg.
 *   3. Computes error = target_angle - current_angle.
 *   4. If |error| > STEER_SERVO_DEADBAND_DEG, sends a STEPPER_CMD_MOVE burst
 *      to q_stepper in the correct direction.
 *
 * Direction convention (assumed; flip SERVO_DIR_FW_IS_RIGHT if wrong):
 *   fw (dir=1) = rack moves RIGHT = positive angle
 *   rev(dir=0) = rack moves LEFT  = negative angle
 */

#include "task_steer_pot.h"
#include "task_stepper.h"
#include "task_console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "FreeRTOS_CLI.h"

#include <string.h>
#include <stdio.h>

/* --------------------------------------------------------------------------
 * Pot is INVERTED: high raw = left (-90 deg), low raw = right (+90 deg).
 * fw (dir=1) physically moves the rack to the RIGHT (+angle).
 * Set to 0 here only if fw moves left on your hardware.
 * -------------------------------------------------------------------------- */
#define SERVO_DIR_FW_IS_RIGHT   1    /* fw = right (confirmed by hardware test) */

/* ADC objects */
static cyhal_adc_t         adc_pot;
static cyhal_adc_channel_t adc_pot_channel;

/* Latest readings */
static volatile uint16_t s_raw          = 0;
static volatile uint8_t  s_percent      = 50;
static volatile int8_t   s_angle        = 0;   /* degrees from pot */
static volatile int8_t   s_target_angle = 0;   /* degrees commanded */

/* Servo / soft-limit enable (default on) */
static volatile bool s_limits_enabled = true;

/* Tracks whether we are currently inside the deadband.
 * Used to send STOP only once on entry rather than every poll tick. */
static bool s_in_deadband = false;

/*---------------------------------------------------------------------------*/
/* Forward declarations                                                      */
/*---------------------------------------------------------------------------*/
static void    task_steer_pot(void *param);
static uint8_t map_raw_to_percent(uint16_t raw);
static int8_t  map_raw_to_angle(uint16_t raw);
static void    servo_correct(int8_t current_angle, int8_t target_angle);

/* CLI */
static BaseType_t cli_steer_pot_status(char *buf, size_t len, const char *cmd);
static BaseType_t cli_steer_pot_enable(char *buf, size_t len, const char *cmd);
static BaseType_t cli_steer_pot_target(char *buf, size_t len, const char *cmd);
static BaseType_t cli_steer_pot_raw(char *buf, size_t len, const char *cmd);

static const CLI_Command_Definition_t xSteerPotStatus = {
    "steer_pot_status",
    "\r\nsteer_pot_status\r\n"
    "  Print pot raw, percent, current angle, target angle.\r\n\r\n",
    cli_steer_pot_status,
    0
};

static const CLI_Command_Definition_t xSteerPotEnable = {
    "steer_pot_enable",
    "\r\nsteer_pot_enable <on|off>\r\n"
    "  Enable or disable closed-loop servo corrections.\r\n\r\n",
    cli_steer_pot_enable,
    1
};

static const CLI_Command_Definition_t xSteerPotTarget = {
    "steer_pot_target",
    "\r\nsteer_pot_target <-90..90>\r\n"
    "  Manually set the servo target angle (degrees).\r\n\r\n",
    cli_steer_pot_target,
    1
};

static const CLI_Command_Definition_t xSteerPotRaw = {
    "steer_pot_raw",
    "\r\nsteer_pot_raw\r\n"
    "  Print raw ADC, mapped angle, target, and error right now.\r\n\r\n",
    cli_steer_pot_raw,
    0
};

/*---------------------------------------------------------------------------*/
/* Init                                                                      */
/*---------------------------------------------------------------------------*/
void task_steer_pot_init(void)
{
    cy_rslt_t rslt;

    rslt = cyhal_adc_init(&adc_pot, PIN_STEER_POT_AIN, NULL);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    const cyhal_adc_channel_config_t adc_channel_config = {
        .enable_averaging  = false,
        .min_acquisition_ns = 1000,
        .enabled           = true
    };

    rslt = cyhal_adc_channel_init_diff(
        &adc_pot_channel,
        &adc_pot,
        PIN_STEER_POT_AIN,
        CYHAL_ADC_VNEG,
        &adc_channel_config);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    FreeRTOS_CLIRegisterCommand(&xSteerPotStatus);
    FreeRTOS_CLIRegisterCommand(&xSteerPotEnable);
    FreeRTOS_CLIRegisterCommand(&xSteerPotTarget);
    FreeRTOS_CLIRegisterCommand(&xSteerPotRaw);

    xTaskCreate(
        task_steer_pot,
        "Task_Steer_Pot",
        512,
        NULL,
        configMAX_PRIORITIES - 5,
        NULL);
}

/*---------------------------------------------------------------------------*/
/* Poll task                                                                 */
/*---------------------------------------------------------------------------*/
static void task_steer_pot(void *param)
{
    (void)param;
    uint32_t log_ticks = 0;   /* throttle debug prints to ~1 Hz */

    for (;;)
    {
        /* 4-sample average to suppress ±3° ADC noise that triggers false corrections */
        uint32_t adc_sum = 0;
        for (int i = 0; i < 4; i++) { adc_sum += cyhal_adc_read_u16(&adc_pot_channel); }
        uint16_t raw = (uint16_t)(adc_sum / 4u);
        s_raw         = raw;
        s_percent     = map_raw_to_percent(raw);
        s_angle       = map_raw_to_angle(raw);

        /* Closed-loop servo correction */
        if (s_limits_enabled)
        {
            servo_correct(s_angle, s_target_angle);
        }

        /* Debug log once per ~50 ticks (50 x 20 ms = 1 s) */
        log_ticks++;
        if (log_ticks >= 50u)
        {
            log_ticks = 0;
            int16_t err = (int16_t)s_target_angle - (int16_t)s_angle;
            task_print_info("[STEER_POT] raw=%u  angle=%d  target=%d  err=%d  servo=%s",
                            (unsigned)raw,
                            (int)s_angle,
                            (int)s_target_angle,
                            (int)err,
                            s_limits_enabled ? "ON" : "OFF");
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/*---------------------------------------------------------------------------*/
/* Closed-loop correction                                                    */
/*---------------------------------------------------------------------------*/
static void servo_correct(int8_t current_angle, int8_t target_angle)
{
    int16_t error     = (int16_t)target_angle - (int16_t)current_angle;
    int16_t abs_error = (error > 0) ? error : -error;

    if (abs_error > STEER_SERVO_DEADBAND_DEG)
    {
        s_in_deadband = false;

        /* Proportional burst: scale steps linearly with error so the motor
         * slows down as it approaches target, preventing overshoot/hunting. */
        int32_t steps = ((int32_t)abs_error * STEER_SERVO_MAX_BURST_STEPS)
                        / STEER_SERVO_FULL_SCALE_DEG;
        if (steps < STEER_SERVO_MIN_BURST_STEPS) steps = STEER_SERVO_MIN_BURST_STEPS;
        if (steps > STEER_SERVO_MAX_BURST_STEPS) steps = STEER_SERVO_MAX_BURST_STEPS;

        stepper_msg_t msg;
        memset(&msg, 0, sizeof(msg));
        msg.type      = STEPPER_CMD_MOVE;
        msg.steps     = steps;
        msg.period_ms = STEER_SERVO_PERIOD_MS;
#if SERVO_DIR_FW_IS_RIGHT
        msg.dir = (error > 0) ? 1u : 0u;   /* fw=right, rev=left */
#else
        msg.dir = (error > 0) ? 0u : 1u;   /* inverted */
#endif
        if (q_stepper != NULL)
        {
            xQueueSendToBack(q_stepper, &msg, 0);
        }
    }
    else
    {
        /* Within deadband. Only act on the FIRST tick we enter — flush all
         * queued bursts so the rack stops with minimal overshoot, then send
         * one STOP. On subsequent ticks while still inside the deadband we do
         * nothing, which means no stale STOPs blocking the queue when the
         * target moves away again. */
        if (!s_in_deadband)
        {
            s_in_deadband = true;

            if (q_stepper != NULL)
            {
                /* Purge any queued move bursts so STOP takes effect after at
                 * most the currently-executing burst (not 3-4 bursts later). */
                xQueueReset(q_stepper);

                stepper_msg_t stop;
                memset(&stop, 0, sizeof(stop));
                stop.type = STEPPER_CMD_STOP;
                xQueueSendToBack(q_stepper, &stop, 0);
            }
        }
        /* else: already stopped and holding — nothing to do */
    }
}

/*---------------------------------------------------------------------------*/
/* Mapping helpers                                                           */
/*---------------------------------------------------------------------------*/

/**
 * Map raw ADC to 0-100% (0 = full left, 100 = full right).
 * Pot is INVERTED: LEFT_RAW (47200) > RIGHT_RAW (30528).
 * Clamps outside the calibrated range.
 */
static uint8_t map_raw_to_percent(uint16_t raw)
{
    /* Inverted pot: high raw = left (0%), low raw = right (100%) */
    if (raw >= (STEER_POT_LEFT_RAW  - STEER_POT_DEADZONE)) return 0u;
    if (raw <= (STEER_POT_RIGHT_RAW + STEER_POT_DEADZONE)) return 100u;

    /* raw decreases from LEFT to RIGHT, so invert the ratio */
    return (uint8_t)(
        ((uint32_t)(STEER_POT_LEFT_RAW - raw) * 100u) /
        (STEER_POT_LEFT_RAW - STEER_POT_RIGHT_RAW)
    );
}

/**
 * Map raw ADC to signed angle in degrees.
 *   STEER_POT_LEFT_RAW  (47200, high) -> -90 deg
 *   STEER_POT_RIGHT_RAW (30528, low)  -> +90 deg
 * Pot is INVERTED so clamp comparisons are flipped.
 * The linear interpolation formula handles inversion automatically because
 * (RIGHT_RAW - LEFT_RAW) is negative, giving the correct sign.
 */
static int8_t map_raw_to_angle(uint16_t raw)
{
    /* Inverted pot: clamp at high end = left, low end = right */
    if (raw >= STEER_POT_LEFT_RAW)  return -90;
    if (raw <= STEER_POT_RIGHT_RAW) return  90;

    /* Linear interpolation — works with negative denominator */
    int32_t angle = (int32_t)((int32_t)raw - (int32_t)STEER_POT_LEFT_RAW) * 180 /
                    (int32_t)((int32_t)STEER_POT_RIGHT_RAW - (int32_t)STEER_POT_LEFT_RAW)
                    - 90;
    return (int8_t)angle;
}

/*---------------------------------------------------------------------------*/
/* Public getters / setters                                                  */
/*---------------------------------------------------------------------------*/
uint16_t steer_pot_get_raw(void)
{
    return s_raw;
}

uint8_t steer_pot_get_percent(void)
{
    return s_percent;
}

int8_t steer_pot_get_angle(void)
{
    return s_angle;
}

void steer_pot_set_target_angle(int8_t angle_deg)
{
    /* Clamp to physical limits */
    if (angle_deg >  90) angle_deg =  90;
    if (angle_deg < -90) angle_deg = -90;
    s_target_angle = angle_deg;
}

int8_t steer_pot_get_target_angle(void)
{
    return s_target_angle;
}

bool steer_pot_limits_enabled(void)
{
    return s_limits_enabled;
}

void steer_pot_set_limits_enabled(bool enabled)
{
    s_limits_enabled = enabled;
}

bool steer_pot_at_min(void)
{
    /* Inverted pot: at_min (full left) = raw at or above LEFT_RAW */
    return (s_raw >= (STEER_POT_LEFT_RAW - STEER_POT_DEADZONE));
}

bool steer_pot_at_max(void)
{
    /* Inverted pot: at_max (full right) = raw at or below RIGHT_RAW */
    return (s_raw <= (STEER_POT_RIGHT_RAW + STEER_POT_DEADZONE));
}

/*---------------------------------------------------------------------------*/
/* CLI handlers                                                              */
/*---------------------------------------------------------------------------*/
static BaseType_t cli_steer_pot_status(char *buf, size_t len, const char *cmd)
{
    (void)cmd;
    snprintf(buf, len,
             "raw=%u  angle=%d deg  target=%d deg  pct=%u%%  servo=%s\r\n",
             (unsigned)s_raw,
             (int)s_angle,
             (int)s_target_angle,
             (unsigned)s_percent,
             s_limits_enabled ? "ON" : "OFF");
    return pdFALSE;
}

static BaseType_t cli_steer_pot_enable(char *buf, size_t len, const char *cmd)
{
    BaseType_t l1;
    const char *p1 = FreeRTOS_CLIGetParameter(cmd, 1, &l1);
    if (p1 == NULL) {
        snprintf(buf, len, "Usage: steer_pot_enable <on|off>\r\n");
        return pdFALSE;
    }

    if (strncmp(p1, "on", (size_t)l1) == 0) {
        s_limits_enabled = true;
        snprintf(buf, len, "Servo loop ENABLED\r\n");
    } else if (strncmp(p1, "off", (size_t)l1) == 0) {
        s_limits_enabled = false;
        snprintf(buf, len, "Servo loop DISABLED\r\n");
    } else {
        snprintf(buf, len, "Usage: steer_pot_enable <on|off>\r\n");
    }

    return pdFALSE;
}

static BaseType_t cli_steer_pot_target(char *buf, size_t len, const char *cmd)
{
    BaseType_t l1;
    const char *p1 = FreeRTOS_CLIGetParameter(cmd, 1, &l1);
    if (p1 == NULL) {
        snprintf(buf, len, "Usage: steer_pot_target <-90..90>\r\n");
        return pdFALSE;
    }

    /* Parse signed integer */
    char tmp[8];
    if (l1 >= (BaseType_t)sizeof(tmp)) {
        snprintf(buf, len, "Error: value out of range\r\n");
        return pdFALSE;
    }
    memcpy(tmp, p1, (size_t)l1);
    tmp[l1] = '\0';

    int angle = atoi(tmp);
    steer_pot_set_target_angle((int8_t)angle);

    snprintf(buf, len, "Target angle set to %d deg\r\n", (int)s_target_angle);
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_steer_pot_raw(char *buf, size_t len, const char *cmd)
{
    (void)cmd;

    /* Take a fresh reading right now (not the cached s_raw) */
    uint16_t raw   = cyhal_adc_read_u16(&adc_pot_channel);
    int8_t   angle = map_raw_to_angle(raw);
    int16_t  err   = (int16_t)s_target_angle - (int16_t)angle;

    snprintf(buf, len,
             "raw=%u  angle=%d deg  target=%d deg  err=%d\r\n"
             "calibration: LEFT=%u  RIGHT=%u\r\n"
             "(raw should be %u at full-left, %u at full-right)\r\n",
             (unsigned)raw,
             (int)angle,
             (int)s_target_angle,
             (int)err,
             (unsigned)STEER_POT_LEFT_RAW,
             (unsigned)STEER_POT_RIGHT_RAW,
             (unsigned)STEER_POT_LEFT_RAW,
             (unsigned)STEER_POT_RIGHT_RAW);
    return pdFALSE;
}
