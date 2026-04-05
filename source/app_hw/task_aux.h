/**
 * @file task_aux.h
 * @brief Auxiliary outputs: headlights, horn, brake light (car side).
 */

#ifndef __TASK_AUX_H__
#define __TASK_AUX_H__

#include "main.h"
#include <stdbool.h>

/* Output pins — adjust to free GPIOs */
#define PIN_AUX_HEADLIGHTS   P5_6
#define PIN_AUX_HORN         P6_7
#define PIN_AUX_BRAKE_LIGHT  P6_0

typedef enum {
    AUX_HEADLIGHTS  = 0,
    AUX_HORN        = 1,
    AUX_BRAKE_LIGHT = 2,
} aux_output_t;

/** Initialize aux GPIO outputs (all off). */
void task_aux_init(void);

/** Set an aux output on or off. Safe to call from any task. */
void task_aux_set(aux_output_t output, bool on);

/** Read current state of an aux output. */
bool task_aux_get(aux_output_t output);

#endif /* __TASK_AUX_H__ */
