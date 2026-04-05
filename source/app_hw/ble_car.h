/**
 * @file ble_car.h
 * @brief BLE Peripheral (car side) using btstack / wiced_bt_* APIs.
 *
 * Advertises as RC_CAR_CHx, receives drive packets written to RC_RX,
 * sends telemetry back via RC_TX notifications.
 *
 * IMPORTANT: After running the BT Configurator, update the handle defines
 * below to match your generated cycfg_gatt_db.h. Look for symbols like:
 *   HDLC_RC_SERVICE_RC_RX_VALUE
 *   HDLC_RC_SERVICE_RC_TX_VALUE
 *   HDLD_RC_SERVICE_RC_TX_CLIENT_CHAR_CONFIG
 */

#ifndef __BLE_CAR_H__
#define __BLE_CAR_H__

#include <stdint.h>
#include <stdbool.h>
#include "packet.h"
#include "cycfg_gatt_db.h"

/* Handles from GeneratedSource/cycfg_gatt_db.h */
#define RC_RX_CHAR_HANDLE       HDLC_CUSTOM_SERVICE_CUSTOM_CHARACTERISTIC_VALUE
#define RC_TX_CHAR_HANDLE       HDLC_CUSTOM_SERVICE_CUSTOM_CHARACTERISTIC_2_VALUE
#define RC_TX_CCCD_HANDLE       HDLD_CUSTOM_SERVICE_CUSTOM_CHARACTERISTIC_2_CLIENT_CHAR_CONFIG

/** Initialize BLE stack as peripheral and start advertising. */
void ble_car_init(void);

/**
 * @brief Send an 8-byte telemetry packet to the connected controller.
 * @param buf  Pointer to RC_PACKET_LEN (8) byte buffer.
 * @return true if notification was queued successfully.
 */
bool ble_car_send_telem(const uint8_t *buf);

/** Returns true if a controller is currently connected. */
bool ble_car_is_connected(void);

#endif /* __BLE_CAR_H__ */
