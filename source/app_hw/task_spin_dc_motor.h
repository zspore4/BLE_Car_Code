#ifndef __TASK_SPIN_DC_MOTOR_H__
#define __TASK_SPIN_DC_MOTOR_H__

#include "main.h"
#include "cyhal.h"
#include "cyhal_pwm.h"

#define PIN_MOTOR_IN1		P12_6
#define PIN_MOTOR_IN2		P12_7

/* Motor control */
typedef enum
{
    MOTOR_COAST = 0,
    MOTOR_FORWARD = 1,
    MOTOR_REVERSE = 2,
    MOTOR_BRAKE = 3
} motor_mode_t;

typedef enum
{
    SRC_BLE = 0,
    SRC_TOF = 1,
} motor_source_t;

typedef struct
{
    motor_mode_t   mode;
    uint32_t       duty_cycle; // 0-100%
    motor_source_t source;
} motor_command_t;

extern cyhal_pwm_t pwm_motor_in1;
extern cyhal_pwm_t pwm_motor_in2;

extern QueueHandle_t q_motor;
void task_spin_dc_motor_init(void);

#endif
