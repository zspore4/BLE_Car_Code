/**
 * @file task_aux.c
 * @brief Auxiliary GPIO outputs for headlights, horn, brake light.
 */

#include "task_aux.h"
#include "cyhal_gpio.h"
#include "cyhal_pwm.h"
#include "task_console.h"

static bool s_state[3] = { false, false, false };
static bool s_aux_initialized = false;

static const cyhal_gpio_t s_gpio_pins[2] = {
    PIN_AUX_HEADLIGHTS,
    PIN_AUX_BRAKE_LIGHT,
};

static const char *s_names[3] = {
    "HEADLIGHTS",
    "HORN",
    "BRAKE_LIGHT",
};

static cyhal_pwm_t s_horn_pwm;

static void horn_set(bool on)
{
    if (on) {
        cyhal_pwm_start(&s_horn_pwm);
    } else {
        cyhal_pwm_stop(&s_horn_pwm);
    }
}

/*---------------------------------------------------------------------------*/
void task_aux_init(void)
{
    for (int i = 0; i < 2; i++) {
        cyhal_gpio_configure(s_gpio_pins[i], CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
        cyhal_gpio_write(s_gpio_pins[i], 0);
    }

    cy_rslt_t rslt = cyhal_pwm_init(&s_horn_pwm, PIN_AUX_HORN, NULL);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);

    uint32_t period_ns = 1000000000u / HORN_PWM_FREQ_HZ;
    rslt = cyhal_pwm_set_period(&s_horn_pwm, period_ns, 0);
    CY_ASSERT(CY_RSLT_SUCCESS == rslt);
    cyhal_pwm_set_duty_cycle(&s_horn_pwm, HORN_PWM_DUTY_PCT, HORN_PWM_FREQ_HZ);
    cyhal_pwm_stop(&s_horn_pwm);

    for (int i = 0; i < 3; i++) {
        s_state[i] = false;
    }
    s_aux_initialized = true;
}

/*---------------------------------------------------------------------------*/
void task_aux_set(aux_output_t output, bool on)
{
    if (!s_aux_initialized) return;
    if ((int)output >= 3) return;
    if (s_state[(int)output] == on) return;  /* no change — suppress print */
    s_state[(int)output] = on;

    if (output == AUX_HORN) {
        horn_set(on);
    } else if (output == AUX_HEADLIGHTS) {
        cyhal_gpio_write(PIN_AUX_HEADLIGHTS, on ? 1u : 0u);
    } else if (output == AUX_BRAKE_LIGHT) {
        cyhal_gpio_write(PIN_AUX_BRAKE_LIGHT, on ? 1u : 0u);
    }
    task_print_info("[AUX] %s -> %s", s_names[(int)output], on ? "ON" : "OFF");
}

/*---------------------------------------------------------------------------*/
bool task_aux_get(aux_output_t output)
{
    if ((int)output >= 3) return false;
    return s_state[(int)output];
}
