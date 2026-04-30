/**
 * @file task_aux.h
 * @brief Auxiliary outputs: headlights, horn, brake light (car side).
 */

#ifndef __TASK_AUX_H__
#define __TASK_AUX_H__

#include "main.h"
#include <stdbool.h>

/* Output pins — adjust to free GPIOs */
#define PIN_AUX_HEADLIGHTS   P9_2
#define PIN_AUX_HORN         P9_6
#define PIN_AUX_BRAKE_LIGHT  P9_3

/* Horn PWM settings */
#define HORN_PWM_FREQ_HZ     400u
#define HORN_PWM_DUTY_PCT    50u

typedef enum {
    AUX_HEADLIGHTS  = 0,
    AUX_HORN        = 1,
    AUX_BRAKE_LIGHT = 2,
    AUX_REVERSE     = 3,
    AUX_CHIRP       = 4,
    AUX_DISCONNECT_CHIRP = 5,
} aux_output_t;

/** Initialize aux GPIO outputs (all off). */
void task_aux_init(void);

/** Set an aux output on or off. Safe to call from any task. */
void task_aux_set(aux_output_t output, bool on);

/** Read current state of an aux output. */
bool task_aux_get(aux_output_t output);

#endif /* __TASK_AUX_H__ */
