/**
 * @file task_spin_dc_motor.c
 * @author Jacob Halverson (jahalverson3@wisc.edu)
 * @brief
 * The Motor on the Mezzanine board will be controlled using a FreeRTOS task.
 *
 * The FreeRTOS task receives commands from a FreeRTOS queue. Other FreeRTOS tasks can send
 * Mode commands to change the motor direction.
 *
 * A FreeRTOS CLI command that allows the user to change the motor from a serial console
 * (task_console.c).
 *
 * @version 0.1
 * @date 2026-02-05
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "task_spin_dc_motor.h"
#include "task_console.h"

/******************************************************************************/
/* Function Declarations                                                      */
/******************************************************************************/
static void task_motor(void *param);

static BaseType_t cli_handler_motor(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString);

/******************************************************************************/
/* Global Variables                                                           */
/******************************************************************************/
/* Queue used to send commands used to control the status Motor */
QueueHandle_t q_motor;

cyhal_pwm_t pwm_motor_in1;
cyhal_pwm_t pwm_motor_in2;

/* Last commanded state — suppress redundant prints */
static motor_mode_t  s_last_mode       = (motor_mode_t)-1;
static uint32_t      s_last_duty_cycle = (uint32_t)-1;

/* The CLI command definition for the Motor command */
static const CLI_Command_Definition_t xDCMotor =
    {
        "motor",                                        /* command text */
        "\r\nmotor <fwd|rev|brake|coast> <speed>\r\n",  /* command help text */
        cli_handler_motor,                              /* The function to run. */
        2                                               /* The user can enter 2 parameters */
};

/******************************************************************************/
/* Static Function Definitions                                                */
/******************************************************************************/

/* This task receives commands from the motor message queue to control the motor.*/
static void task_motor(void *param)
{
  motor_command_t motor_command;

  /* Suppress warning for unused parameter */
  (void)param;

  /* Repeatedly running part of the task */
  for (;;)
  {
    xQueueReceive(q_motor, &motor_command, portMAX_DELAY);

    bool changed = (motor_command.mode       != s_last_mode) ||
                   (motor_command.duty_cycle != s_last_duty_cycle);
    s_last_mode       = motor_command.mode;
    s_last_duty_cycle = motor_command.duty_cycle;

    switch (motor_command.mode)
    {
      case MOTOR_FORWARD:
        cyhal_pwm_set_duty_cycle(&pwm_motor_in1, motor_command.duty_cycle, 100);
        cyhal_pwm_set_duty_cycle(&pwm_motor_in2, 0, 100);
        if (changed) task_print_info("Motor: Forward %d%%", motor_command.duty_cycle);
        break;
      case MOTOR_REVERSE:
        cyhal_pwm_set_duty_cycle(&pwm_motor_in1, 0, 100);
        cyhal_pwm_set_duty_cycle(&pwm_motor_in2, motor_command.duty_cycle, 100);
        if (changed) task_print_info("Motor: Reverse %d%%", motor_command.duty_cycle);
        break;
      case MOTOR_BRAKE:
        cyhal_pwm_set_duty_cycle(&pwm_motor_in1, 100, 100);
        cyhal_pwm_set_duty_cycle(&pwm_motor_in2, 100, 100);
        if (changed) task_print_info("Motor: Brake");
        break;
      case MOTOR_COAST:
        cyhal_pwm_set_duty_cycle(&pwm_motor_in1, 0, 100);
        cyhal_pwm_set_duty_cycle(&pwm_motor_in2, 0, 100);
        if (changed) task_print_info("Motor: Coast");
        break;
      default:
        task_print_info("Motor: Error - Unknown Mode");
        break;
    }
  }
}

/* FreeRTOS CLI Handler for the 'motor' command */
static BaseType_t cli_handler_motor(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
  const char *pcParamMode, *pcParamSpeed;
  motor_command_t motor_command;

  BaseType_t xLenMode, xLenSpeed;

  /* Remove compile time warnings about unused parameters, and check the
  write buffer is not NULL.  NOTE - for simplicity, this example assumes the
  write buffer length is adequate, so does not check for buffer overflows. */
  (void)pcCommandString;
  (void)xWriteBufferLen;
  configASSERT(pcWriteBuffer);

  /* Obtain the parameter Mode. */
  pcParamMode = FreeRTOS_CLIGetParameter(
      pcCommandString,        /* The command string itself. */
      1,                      /* Return the 1st parameter. */
      &xLenMode               /* Store the parameter string length. */
  );
  /* Sanity check something was returned. */
  configASSERT(pcParamMode);

  /* Obtain the parameter Speed. */
  pcParamSpeed = FreeRTOS_CLIGetParameter(
      pcCommandString,        /* The command string itself. */
      2,                      /* Return the 2nd parameter. */
      &xLenSpeed              /* Store the parameter string length. */
  );
  /* Sanity check something was returned. */
  configASSERT(pcParamSpeed);

  /* Logic Command Translation */
  if (strncmp(pcParamMode, "fwd", xLenMode) == 0)
  {
    motor_command.mode = MOTOR_FORWARD;
  }
  else if (strncmp(pcParamMode, "rev", xLenMode) == 0)
  {
    motor_command.mode = MOTOR_REVERSE;
  }
  else if (strncmp(pcParamMode, "brake", xLenMode) == 0)
  {
    motor_command.mode = MOTOR_BRAKE;
  }
  else if (strncmp(pcParamMode, "coast", xLenMode) == 0)
  {
    motor_command.mode = MOTOR_COAST;
  }
  else
  {
    /* Invalid mode parameter */
    snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Invalid Mode. Use fwd, rev, brake, or coast.\r\n");
    return pdFALSE;
  }

  /* Speed Parsing */
  if (pcParamSpeed != NULL)
  {
    motor_command.duty_cycle = (uint32_t)atoi(pcParamSpeed);
    if (motor_command.duty_cycle > 100)
    {
      /* Invalid speed parameter */
      snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Invalid Speed. Use a value between 0-100.\r\n");
      return pdFALSE;
    }
  }
  else
  {
    /* Missing speed parameter */
    snprintf(pcWriteBuffer, xWriteBufferLen, "Error: Missing Speed parameter between 0-100.\r\n");
    return pdFALSE;
  }

  //  Send the message to the motor task
  xQueueSendToBack(q_motor, &motor_command, portMAX_DELAY);

  /* Nothing to return, so zero out the pcWriteBuffer. */
  memset(pcWriteBuffer, 0, xWriteBufferLen);

  /* Indicate that the command has completed */
  return pdFALSE;
}

/******************************************************************************/
/* Public Function Definitions                                                */
/******************************************************************************/
void task_spin_dc_motor_init(void)
{
  // Setup pins and pwm for motor hardware with mezzanine board
  cy_rslt_t rslt;

  // Initialize the pin that controls the In1
  rslt = cyhal_pwm_init(&pwm_motor_in1, PIN_MOTOR_IN1, NULL);
  CY_ASSERT(CY_RSLT_SUCCESS == rslt);
  // Set frequency to 10kHz. Period (in ns) = 1,000,000,000 / frequency
  // 1,000,000,000 / 10,000 = 100,000 ns
  rslt = cyhal_pwm_set_period(&pwm_motor_in1, 100000, 0); 
  CY_ASSERT(CY_RSLT_SUCCESS == rslt);
  cyhal_pwm_set_duty_cycle(&pwm_motor_in1, 0, 100);
  cyhal_pwm_start(&pwm_motor_in1);

  // Initialize the pin that controls the IN2
  rslt = cyhal_pwm_init(&pwm_motor_in2, PIN_MOTOR_IN2, NULL);
  CY_ASSERT(CY_RSLT_SUCCESS == rslt);
  rslt = cyhal_pwm_set_period(&pwm_motor_in2, 100000, 0); 
  CY_ASSERT(CY_RSLT_SUCCESS == rslt);
  cyhal_pwm_set_duty_cycle(&pwm_motor_in2, 0, 100);
  cyhal_pwm_start(&pwm_motor_in2);

  /* Create the Queue used to control the Motor*/
  q_motor = xQueueCreate(5, sizeof(motor_command_t));
  configASSERT(q_motor != NULL);

  /* Register the CLI command */
  FreeRTOS_CLIRegisterCommand(&xDCMotor);

  /* Create the task that will control the Motor */
  xTaskCreate(
      task_motor,
      "Task_Motor",
      1024,
      NULL,
      configMAX_PRIORITIES - 4,
      NULL);
}