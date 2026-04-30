/**
 * @file task_steer_pot.h
 * @brief Steering potentiometer — closed-loop servo feedback for stepper.
 *
 * The pot maps the physical rack position to an ADC value:
 *   36752  ->  -90 deg  (full left)
 *   47200  ->  +90 deg  (full right)
 *
 * task_car sets the target angle via steer_pot_set_target_angle().
 * The poll loop in task_steer_pot reads the ADC, computes the error,
 * and sends correction bursts to q_stepper automatically.
 */

#ifndef __TASK_STEER_POT_H__
#define __TASK_STEER_POT_H__

#include "main.h"
#include <stdbool.h>
#include <stdint.h>

/* Steering pot ADC pin (car board) */
#define PIN_STEER_POT_AIN        P10_6

/* Calibrated ADC endpoints (measured on hardware — pot is INVERTED):
 *   high raw = rack left, low raw = rack right
 *   Full left  (raw 47200) -> -90 deg
 *   Full right (raw 30528) -> +90 deg
 */
#define STEER_POT_LEFT_RAW       48200u   /* expanded from 47200 */
#define STEER_POT_RIGHT_RAW      29528u   /* expanded from 30528 */

/* Keep legacy names mapped to calibrated values for compat */
#define STEER_POT_MIN_RAW        STEER_POT_LEFT_RAW
#define STEER_POT_MAX_RAW        STEER_POT_RIGHT_RAW
#define STEER_POT_DEADZONE       50u

/* ----- Servo closed-loop tuning ----- */
/** Angle error (degrees) below which no correction is sent. */
#define STEER_SERVO_DEADBAND_DEG    8
/** Max steps per correction burst (sent when error >= STEER_SERVO_FULL_SCALE_DEG). */
#define STEER_SERVO_MAX_BURST_STEPS 12
/** Min steps per burst when outside the deadband (prevents stalling on tiny errors). */
#define STEER_SERVO_MIN_BURST_STEPS 2
/** Error magnitude (degrees) that maps to MAX_BURST_STEPS. Errors above this clamp to max. */
#define STEER_SERVO_FULL_SCALE_DEG  45
/** Step pulse period for servo corrections (ms). Quarter step is 4x larger per step,
 *  so use 4x longer period to keep similar rack approach speed. */
#define STEER_SERVO_PERIOD_MS       8u

/* ----- Public API ----- */

/** Initialize the steering pot task + CLI. */
void task_steer_pot_init(void);

/** Returns latest raw ADC value. */
uint16_t steer_pot_get_raw(void);

/** Returns latest 0-100% position (0=full left, 100=full right). */
uint8_t steer_pot_get_percent(void);

/** Returns the current rack angle derived from the pot (-90 to +90 deg). */
int8_t steer_pot_get_angle(void);

/** Set the desired target angle for the closed-loop servo (-90 to +90 deg). */
void steer_pot_set_target_angle(int8_t angle_deg);

/** Returns the current target angle. */
int8_t steer_pot_get_target_angle(void);

/** Returns true when the servo/soft-limit loop is enabled. */
bool steer_pot_limits_enabled(void);

/** Enable or disable the servo correction loop. */
void steer_pot_set_limits_enabled(bool enabled);

/** Returns true if pot is at or beyond the left limit. */
bool steer_pot_at_min(void);

/** Returns true if pot is at or beyond the right limit. */
bool steer_pot_at_max(void);

#endif /* __TASK_STEER_POT_H__ */
