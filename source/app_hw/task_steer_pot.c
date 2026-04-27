/**
 * @file task_steer_pot.c
 * @brief Steering potentiometer monitor for stepper soft limits.
 */

#include "task_steer_pot.h"
#include "task_console.h"
#include "FreeRTOS.h"
#include "task.h"
#include "FreeRTOS_CLI.h"

#include <string.h>
#include <stdio.h>

/* ADC objects */
static cyhal_adc_t adc_pot;
static cyhal_adc_channel_t adc_pot_channel;

/* Latest readings */
static volatile uint16_t s_raw = 0;
static volatile uint8_t  s_percent = 50;

/* Soft limit enable (default on to prevent over-travel) */
static volatile bool s_limits_enabled = true;

/*---------------------------------------------------------------------------*/
static void task_steer_pot(void *param);
static uint8_t map_raw_to_percent(uint16_t raw);

/* CLI */
static BaseType_t cli_steer_pot_status(char *buf, size_t len, const char *cmd);
static BaseType_t cli_steer_pot_enable(char *buf, size_t len, const char *cmd);

static const CLI_Command_Definition_t xSteerPotStatus = {
    "steer_pot_status",
    "\r\nsteer_pot_status\r\n",
    cli_steer_pot_status,
    0
};

static const CLI_Command_Definition_t xSteerPotEnable = {
    "steer_pot_enable",
    "\r\nsteer_pot_enable <on|off>\r\n",
    cli_steer_pot_enable,
    1
};

/*---------------------------------------------------------------------------*/
void task_steer_pot_init(void)
{
    cy_rslt_t rslt;

    rslt = cyhal_adc_init(&adc_pot, PIN_STEER_POT_AIN, NULL);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    const cyhal_adc_channel_config_t adc_channel_config = {
        .enable_averaging = false,
        .min_acquisition_ns = 1000,
        .enabled = true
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

    xTaskCreate(
        task_steer_pot,
        "Task_Steer_Pot",
        512,
        NULL,
        configMAX_PRIORITIES - 5,
        NULL);
}

/*---------------------------------------------------------------------------*/
static void task_steer_pot(void *param)
{
    (void)param;

    for (;;)
    {
        uint16_t raw = cyhal_adc_read_u16(&adc_pot_channel);
        s_raw = raw;
        s_percent = map_raw_to_percent(raw);

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/*---------------------------------------------------------------------------*/
static uint8_t map_raw_to_percent(uint16_t raw)
{
    if (raw <= (STEER_POT_MIN_RAW + STEER_POT_DEADZONE)) {
        return 0;
    }
    if (raw >= (STEER_POT_MAX_RAW - STEER_POT_DEADZONE)) {
        return 100;
    }
    return (uint8_t)(((uint32_t)(raw - STEER_POT_MIN_RAW) * 100u) /
                     (STEER_POT_MAX_RAW - STEER_POT_MIN_RAW));
}

/*---------------------------------------------------------------------------*/
uint16_t steer_pot_get_raw(void)
{
    return s_raw;
}

uint8_t steer_pot_get_percent(void)
{
    return s_percent;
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
    return (s_raw <= (STEER_POT_MIN_RAW + STEER_POT_DEADZONE));
}

bool steer_pot_at_max(void)
{
    return (s_raw >= (STEER_POT_MAX_RAW - STEER_POT_DEADZONE));
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_steer_pot_status(char *buf, size_t len, const char *cmd)
{
    (void)cmd;
    snprintf(buf, len,
             "raw=%u percent=%u limits=%s min=%u max=%u\r\n",
             (unsigned)s_raw,
             (unsigned)s_percent,
             s_limits_enabled ? "ON" : "OFF",
             (unsigned)STEER_POT_MIN_RAW,
             (unsigned)STEER_POT_MAX_RAW);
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

    if (strncmp(p1, "on", l1) == 0) {
        s_limits_enabled = true;
        snprintf(buf, len, "Steer pot limits ENABLED\r\n");
    } else if (strncmp(p1, "off", l1) == 0) {
        s_limits_enabled = false;
        snprintf(buf, len, "Steer pot limits DISABLED\r\n");
    } else {
        snprintf(buf, len, "Usage: steer_pot_enable <on|off>\r\n");
    }

    return pdFALSE;
}
