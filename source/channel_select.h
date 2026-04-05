/**
 * @file channel_select.h
 * @brief Reads two GPIO pins to determine BLE channel (0-3).
 *        SW pull-downs ensure channel 0 by default (switches open).
 *
 *  Switch CH1 | Switch CH0 | Channel | BLE Device Name
 *  -----------+------------+---------+----------------
 *     open    |    open    |    0    | RC_CAR_CH0
 *     open    |   closed   |    1    | RC_CAR_CH1
 *    closed   |    open    |    2    | RC_CAR_CH2
 *    closed   |   closed   |    3    | RC_CAR_CH3
 */

#ifndef __CHANNEL_SELECT_H__
#define __CHANNEL_SELECT_H__

#include <stdint.h>
#include <stddef.h>

/* Adjust these to free GPIOs on your board */
#define PIN_CH0   P10_0
#define PIN_CH1   P10_1

/**
 * @brief Initialize channel select GPIO pins with pull-downs.
 *        Call once at startup before channel_select_get().
 */
void channel_select_init(void);

/**
 * @brief Read the channel pins and return channel number 0-3.
 */
uint8_t channel_select_get(void);

/**
 * @brief Fill name_buf with the BLE advertisement name for the given role.
 * @param is_car  1 = car peripheral name, 0 = controller scans for this name
 * @param name_buf output buffer
 * @param buf_len  size of buffer (must be >= 12)
 */
void channel_select_get_ble_name(uint8_t is_car,
                                 char *name_buf,
                                 size_t buf_len);

#endif /* __CHANNEL_SELECT_H__ */
