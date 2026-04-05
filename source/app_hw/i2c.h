/*
 * i2c.h
 *
 *  Created on: Jan 21, 2022
 *      Author: Joe Krachey
 */

#ifndef __I2C_H__
#define __I2C_H__

#include "main.h"
#include "ece453_pins.h"

/* Macros */
#define I2C_MASTER_FREQUENCY 100000u

/* Public Global Variables */
extern cyhal_i2c_t i2c_master_obj;
extern SemaphoreHandle_t Semaphore_I2C;


/* Public API */

/** Initialize the I2C bus to the specified module site
 *
 * @param - None
 */
cy_rslt_t i2c_init(module_site_t module_site);

/** Get the SDA and SCL pin numbers for a given module site.
 *
 * @param module_site - the module site to look up
 * @param p_sda       - output: SDA pin
 * @param p_scl       - output: SCL pin
 * @return CY_RSLT_SUCCESS, or CY_RSLT_MODULE_DRIVER_SCB on invalid site
 */
cy_rslt_t get_i2c_pins(module_site_t module_site,
                        cyhal_gpio_t *p_sda,
                        cyhal_gpio_t *p_scl);

#endif /* I2C_H_ */
//