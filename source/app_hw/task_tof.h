#ifndef __TASK_TOF_H__
#define __TASK_TOF_H__

#include "main.h"
#include "ece453_pins.h"

#define PIN_TOF_XSHUT MOD_0_PIN_IO_0
#define PIN_TOF_GPIO1 MOD_0_PIN_IO_1

// Datasheet shows 0x52/0x53 as 8-bit address, but HAL wants the 7-bit version
#define VL53L3CX_I2C_ADDR_7BIT (0x52 >> 1)

/* ToF operations that this gatekeeper task supports. */
typedef enum
{
  TOF_READ = 0,
  TOF_RESET = 1,
} tof_operation_t;

/* Status codes returned by this gatekeeper task. */
typedef enum
{
  TOF_STATUS_OK = 0,
  TOF_STATUS_ERR = 1,
} tof_status_t;

/* Response packet  */
typedef struct
{
  /* Output fields (filled by the gatekeeper on a READ) */
  uint16_t distance_mm;
  tof_status_t status;
  tof_operation_t operation;
} tof_response_t;

/* Queues exposed for others to use for this sensor */
extern QueueHandle_t q_tof_req;
extern QueueHandle_t q_tof_rsp;

/* Which module site the tof sensor is connected to */
extern module_site_t tof_module_site;

/* Initializes the queues, registers CLI commands, and overall
 * creates the ToF gatekeeper task. */
void task_tof_init(void);

#endif
