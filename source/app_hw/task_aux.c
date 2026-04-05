/**
 * @file task_aux.c
 * @brief Auxiliary GPIO outputs for headlights, horn, brake light.
 */

#include "task_aux.h"
#include "cyhal_gpio.h"
#include "task_console.h"

static bool s_state[3] = { false, false, false };

static const cyhal_gpio_t s_pins[3] = {
    PIN_AUX_HEADLIGHTS,
    PIN_AUX_HORN,
    PIN_AUX_BRAKE_LIGHT,
};

static const char *s_names[3] = {
    "HEADLIGHTS",
    "HORN",
    "BRAKE_LIGHT",
};

/*---------------------------------------------------------------------------*/
void task_aux_init(void)
{
    for (int i = 0; i < 3; i++) {
        cyhal_gpio_configure(s_pins[i], CYHAL_GPIO_DIR_OUTPUT, CYHAL_GPIO_DRIVE_STRONG);
        cyhal_gpio_write(s_pins[i], 0);
        s_state[i] = false;
    }
}

/*---------------------------------------------------------------------------*/
void task_aux_set(aux_output_t output, bool on)
{
    if ((int)output >= 3) return;
    if (s_state[(int)output] == on) return;  /* no change — suppress print */
    s_state[(int)output] = on;
    cyhal_gpio_write(s_pins[(int)output], on ? 1u : 0u);
    task_print_info("[AUX] %s -> %s", s_names[(int)output], on ? "ON" : "OFF");
}

/*---------------------------------------------------------------------------*/
bool task_aux_get(aux_output_t output)
{
    if ((int)output >= 3) return false;
    return s_state[(int)output];
}
