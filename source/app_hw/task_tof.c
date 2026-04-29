/**
 * @file task_tof.c
 * @author William Dwyer (william.dwyer@wisc.edu)
 * @brief
 * The time of flight sensor be controlled using a FreeRTOS task.
 *
 * The FreeRTOS task receives commands from a FreeRTOS queue. Other FreeRTOS tasks can send
 * TOF_READcommands to get the latest value of the ToF sensor.
 *
 * A FreeRTOS CLI command that allows the user to get a 
 * distance reading from a serial console (task_tof.c).
 *
 * @version 0.1
 * @date 2026-02-06
 *
 * @copyright Copyright (c) 2026
 *
 */
#include "task_tof.h"
#include "task_console.h"
#include "i2c.h"

#include "vl53lx_api.h"
#include "vl53lx_platform.h"
#include "vl53lx_platform_init.h"
#include "vl53lx_error_codes.h"

/******************************************************************************/
/* Function Declarations                                                      */
/******************************************************************************/
static void task_tof(void *param);

static BaseType_t cli_handler_tof(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString);

static bool tof_init_and_reset();

/******************************************************************************/
/* Global Variables                                                           */
/******************************************************************************/
/* Queue used to send commands to read and send back the distance */
QueueHandle_t q_tof_req;
QueueHandle_t q_tof_rsp;

/* Which module site the tof sensor is connected to */
module_site_t tof_module_site;

/* ToF handle*/
VL53LX_Dev_t dev;

/* Set to false if sensor is not connected or fails to initialize */
static bool tof_sensor_available = false;

/* The CLI command definition for the blink command */
static const CLI_Command_Definition_t xTof =
    {
        "tof",                      /* command text */
        "\r\ntof <read_distance | reset>\r\n",         /* command help text */
        cli_handler_tof,            /* The function to run. */
        1                           /* The user can enter 1 parameters */
};

/******************************************************************************/
/* Static Function Definitions                                                */
/******************************************************************************/

/* This task receives commands to read the distance from the ToF sensor */
static void task_tof(void *param)
{
  tof_operation_t operation_type;
  tof_response_t response;
  VL53LX_Error status;
  uint8_t ready = 0;

  /* Suppress warning for unused parameter */
  (void)param;

  /* Repeatedly running part of the task */
  for (;;)
  {
    // Check the queue
    xQueueReceive(q_tof_req, &operation_type, portMAX_DELAY);

    /* If the sensor was never successfully initialized, reply with error */
    if (!tof_sensor_available)
    {
      response.operation = operation_type;
      response.status    = TOF_STATUS_ERR;
      response.distance_mm = 0;
      xQueueSendToBack(q_tof_rsp, &response, portMAX_DELAY);
      continue;
    }

    // do read operation
    if (operation_type == TOF_READ)
    {
      response.operation = TOF_READ;
      ready = 0;
      status = VL53LX_GetMeasurementDataReady(&dev, &ready);
      if (status != VL53LX_ERROR_NONE)
      {
        task_print_error("[TOF] GetMeasurementDataReady failed: %d", status);
        response.status = TOF_STATUS_ERR;
        response.distance_mm = 0;
        xQueueSendToBack(q_tof_rsp, &response, portMAX_DELAY);
      }
      else if (ready)
      {
        VL53LX_MultiRangingData_t data;
        status = VL53LX_GetMultiRangingData(&dev, &data);
        if (status != VL53LX_ERROR_NONE)
        {
          task_print_error("[TOF] GetMultiRangingData failed: %d", status);
          response.status = TOF_STATUS_ERR;
          response.distance_mm = 0;
        }
        else
        {
          response.status = TOF_STATUS_OK;
          
          if (data.RangeData[0].RangeStatus == 0) {
              response.distance_mm = data.RangeData[0].RangeMilliMeter;
          } else {
              /* Reading is invalid (e.g. out of range, tape on sensor, phase fail).
               * Return a very large distance so we don't accidentally trigger the brake. */
              response.distance_mm = 9999; 
          }
          
          /* Only log if StreamCount == 0 (first read) to see if it's spuriously triggering */
          if (data.StreamCount == 0) {
              task_print_info("[TOF] First read success. RangeStatus=%d, dist=%u", 
                              data.RangeData[0].RangeStatus, response.distance_mm);
          }
          
          status = VL53LX_ClearInterruptAndStartMeasurement(&dev);
          if (status != VL53LX_ERROR_NONE) {
              task_print_error("[TOF] ClearInterrupt failed: %d", status);
          }
        }
        xQueueSendToBack(q_tof_rsp, &response, portMAX_DELAY);
      }
      else
      {
        /* Sensor not ready yet — return error so caller doesn't block */
        // task_print_warning("[TOF] Data not ready"); /* Commented out to prevent spam */
        response.status = TOF_STATUS_ERR;
        response.distance_mm = 0;
        xQueueSendToBack(q_tof_rsp, &response, portMAX_DELAY);
      }
    }
    // If this is a TOF_RESET function call, then just re-init the sensor
    else if (operation_type == TOF_RESET)
    {
      tof_sensor_available = tof_init_and_reset();

      response.operation   = TOF_RESET;
      response.distance_mm = 0;
      response.status      = tof_sensor_available ? TOF_STATUS_OK : TOF_STATUS_ERR;

      xQueueSendToBack(q_tof_rsp, &response, portMAX_DELAY);
    }
  }
}

/* FreeRTOS CLI Handler for the 'read_distance' and 'reset' commands */
static BaseType_t cli_handler_tof(
    char *pcWriteBuffer,
    size_t xWriteBufferLen,
    const char *pcCommandString)
{
  const char *pcParameter;
  tof_operation_t operation_type;
  tof_response_t response;

  BaseType_t xParameterStringLength;

  /* Remove compile time warnings about unused parameters, and check the
  write buffer is not NULL.  NOTE - for simplicity, this example assumes the
  write buffer length is adequate, so does not check for buffer overflows. */
  (void)pcCommandString;
  (void)xWriteBufferLen;
  configASSERT(pcWriteBuffer);

  /* Obtain the parameter string. */
  pcParameter = FreeRTOS_CLIGetParameter(
      pcCommandString,        /* The command string itself. */
      1,                      /* Return the 1st parameter. */
      &xParameterStringLength /* Store the parameter string length. */
  );
  
  /* Sanity check something was returned. */
  configASSERT(pcParameter);

  /* Copy ONLY the parameter to pcWriteBuffer */
  memset(pcWriteBuffer, 0x00, xWriteBufferLen);
  strncat(pcWriteBuffer, pcParameter, xParameterStringLength);

  // Check if we received anything other than "read"
  if (strcmp(pcWriteBuffer, "read_distance") == 0)
  {
    // Send the message to the read task
    operation_type = TOF_READ;
    xQueueSendToBack(q_tof_req, &operation_type, portMAX_DELAY);

    // Wait for response from the rsp queue
    xQueueReceive(q_tof_rsp, &response, portMAX_DELAY);

    // Print the distance
    if(response.status != TOF_STATUS_OK || response.operation != TOF_READ)
    {
      memset(pcWriteBuffer, 0x00, xWriteBufferLen);
      snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nFailed to read distance\r\n");
    }
    else
    {
      memset(pcWriteBuffer, 0x00, xWriteBufferLen);
      snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nDistance: %u mm\r\n", (unsigned)response.distance_mm);
    }

    /* Indicate that the command has completed */
    return pdFALSE;
  }
  else if (strcmp(pcWriteBuffer, "reset") == 0)
  {
    // Send the message to the read task
    operation_type = TOF_RESET;
    xQueueSendToBack(q_tof_req, &operation_type, portMAX_DELAY);

    // Wait for response from the rsp queue
    xQueueReceive(q_tof_rsp, &response, portMAX_DELAY);

    // Print the distance
    if(response.status != TOF_STATUS_OK || response.operation != TOF_RESET)
    {
      memset(pcWriteBuffer, 0x00, xWriteBufferLen);
      snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nFailed to reset device\r\n");
    }
    else
    {
      memset(pcWriteBuffer, 0x00, xWriteBufferLen);
      snprintf(pcWriteBuffer, xWriteBufferLen, "\r\nDevice successfully reset\r\n");
    }

    /* Indicate that the command has completed */
    return pdFALSE;
  }
  else
  {
    /* Return a string indicating an invalid parameter. */
    memset(pcWriteBuffer, 0x00, xWriteBufferLen);
    sprintf(pcWriteBuffer, "Error... invalid parameter\n\r");
    return pdFALSE;
  }

}

/* Initializes the sensor (used upon reset and in initialization sequence).
 * Returns true if all steps succeed, false if the sensor is not present
 * or any step fails. Does NOT assert — caller handles the failure. */
static bool tof_init_and_reset()
{
  VL53LX_Error status;

  status = VL53LX_WaitDeviceBooted(&dev);
  if (status != VL53LX_ERROR_NONE) {
    task_print_warning("[TOF] WaitDeviceBooted failed (%d) — sensor not available", status);
    return false;
  }

  status = VL53LX_DataInit(&dev);
  if (status != VL53LX_ERROR_NONE) {
    task_print_warning("[TOF] DataInit failed (%d)", status);
    return false;
  }

  status = VL53LX_SetDistanceMode(&dev, VL53LX_DISTANCEMODE_LONG);
  if (status != VL53LX_ERROR_NONE) {
    task_print_warning("[TOF] SetDistanceMode failed (%d)", status);
    return false;
  }

  status = VL53LX_SetMeasurementTimingBudgetMicroSeconds(&dev, 50000);
  if (status != VL53LX_ERROR_NONE) {
    task_print_warning("[TOF] SetTimingBudget failed (%d)", status);
    return false;
  }

  status = VL53LX_StartMeasurement(&dev);
  if (status != VL53LX_ERROR_NONE) {
    task_print_warning("[TOF] StartMeasurement failed (%d)", status);
    return false;
  }

  return true;
}

/******************************************************************************/
/* Public Function Definitions                                                */
/******************************************************************************/
void task_tof_init(void)
{
  cy_rslt_t rslt;

  // Hardcoded based on schematic
  dev.pin_scl = P9_0;
  dev.pin_sda = P9_1;
  dev.pin_xshut = P9_4;

  // initialize everything in the sensor
  VL53LX_Error status;
  status = VL53LX_platform_init(
    &dev,
    0x29,           // I2C slave address for VL53L4CX (7-bit address)
    0,              // comms_type (not used in this example)
    100             // comms_speed_khz (100 kHz I2C speed due to 10k pull-ups)
  );
  if (status != VL53LX_ERROR_NONE) {
    task_print_warning("[TOF] platform_init failed (%d) — sensor not available", status);
    tof_sensor_available = false;
  } else {
    tof_sensor_available = tof_init_and_reset();
  }

  if (tof_sensor_available) {
    task_print_info("[TOF] Sensor initialized OK");
  } else {
    task_print_warning("[TOF] Sensor unavailable — ToF reads will return error");
  }

tof_create_task:
  /* Create the Queue used to control when reads are performed */
  q_tof_req = xQueueCreate(1, sizeof(tof_operation_t));

  /* Create the Queue used to return the values being read out */
  q_tof_rsp = xQueueCreate(1, sizeof(tof_response_t));

  /* Register the CLI command */
  FreeRTOS_CLIRegisterCommand(&xTof);

  /* Create the task that will control the status ToF sensor */
  xTaskCreate(
      task_tof,
      "Task_ToF",
      5*configMINIMAL_STACK_SIZE,  // Increased stack size to match console tasks
      NULL,
      configMAX_PRIORITIES - 6,
      NULL);
}