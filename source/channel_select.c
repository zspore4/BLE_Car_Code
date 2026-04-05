/**
 * @file channel_select.c
 * @brief Channel selection via two GPIO pins with software pull-downs.
 */

#include "channel_select.h"
#include "cyhal_gpio.h"
#include <stdio.h>
#include <string.h>

/*---------------------------------------------------------------------------*/
void channel_select_init(void)
{
    /* Configure with pull-down so open switch = logic 0 */
    cyhal_gpio_configure(PIN_CH0, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_PULLDOWN);
    cyhal_gpio_configure(PIN_CH1, CYHAL_GPIO_DIR_INPUT, CYHAL_GPIO_DRIVE_PULLDOWN);
}

/*---------------------------------------------------------------------------*/
uint8_t channel_select_get(void)
{
    uint8_t ch0 = cyhal_gpio_read(PIN_CH0) ? 1u : 0u;
    uint8_t ch1 = cyhal_gpio_read(PIN_CH1) ? 1u : 0u;
    return (uint8_t)((ch1 << 1u) | ch0);
}

/*---------------------------------------------------------------------------*/
void channel_select_get_ble_name(uint8_t is_car,
                                 char *name_buf,
                                 size_t buf_len)
{
    uint8_t ch = channel_select_get();
    (void)is_car; /* Both sides use the same name; car advertises, ctrl scans */
    snprintf(name_buf, buf_len, "RC_CAR_CH%u", (unsigned)ch);
}
