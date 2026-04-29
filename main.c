/**
 * @file main.c  [rc_car]
 * @brief RC Car — PSoC 6 BLE Peripheral
 *
 * Peripheral role: advertises as RC_CAR_CHx, receives drive/steer/aux packets,
 * and sends telemetry back to the controller.
 */

#include "main.h"
#include "source/app_hw/task_console.h"
#include "source/app_hw/task_blink.h"
#include "source/app_hw/task_tof.h"
#include "source/app_hw/task_spin_dc_motor.h"
#include "source/app_hw/task_stepper.h"
#include "source/channel_select.h"
#include "source/app_hw/task_steer_pot.h"
#include "source/app_hw/task_aux.h"
#include "source/app_hw/task_car.h"
#include "source/app_hw/ble_car.h"

int main(void)
{
    cy_rslt_t rslt;

    rslt = cybsp_init();
    CY_ASSERT(rslt == CY_RSLT_SUCCESS);
    __enable_irq();

    /* Determine channel before printing anything */
    channel_select_init();
    uint8_t ch = channel_select_get();

    task_console_init();
    task_print_info("=== RC CAR BOOT (channel %u) ===", ch);

    task_blink_init();
    task_spin_dc_motor_init();
    // task_steer_pot_init();
    // task_stepper_init();
    // task_tof_init();
    task_aux_init();
    task_car_init();   /* must come after motor/stepper/tof/aux inits */
    ble_car_init();    /* starts advertising */

    vTaskStartScheduler();

    for (;;) {}
}
/* [] END OF FILE */
