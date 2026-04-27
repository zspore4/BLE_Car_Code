/**
 * @file task_steer_pot.h
 * @brief Steering potentiometer monitor for stepper soft limits.
 */

#ifndef __TASK_STEER_POT_H__
#define __TASK_STEER_POT_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Steering pot ADC pin (car board) */
#define PIN_STEER_POT_AIN   P10_6

/* Default raw range (dummy until calibrated) */
#define STEER_POT_MIN_RAW   0u
#define STEER_POT_MAX_RAW   65520u
#define STEER_POT_DEADZONE  50u

/** Initialize the steering pot task + CLI. */
void task_steer_pot_init(void);

/** Returns latest raw ADC value. */
uint16_t steer_pot_get_raw(void);

/** Returns latest 0-100% position (0=full left, 100=full right). */
uint8_t steer_pot_get_percent(void);

/** Returns true when soft limits are enabled. */
bool steer_pot_limits_enabled(void);

/** Enable or disable soft limits. */
void steer_pot_set_limits_enabled(bool enabled);

/** Returns true if at or beyond the min limit. */
bool steer_pot_at_min(void);

/** Returns true if at or beyond the max limit. */
bool steer_pot_at_max(void);

#endif /* __TASK_STEER_POT_H__ */
