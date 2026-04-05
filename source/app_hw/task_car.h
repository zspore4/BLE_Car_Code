/**
 * @file task_car.h
 * @brief Main car control task — decodes BLE packets and dispatches to
 *        motor, stepper, and aux subsystems.
 */

#ifndef __TASK_CAR_H__
#define __TASK_CAR_H__

#include "main.h"
#include "packet.h"
#include "FreeRTOS.h"
#include "queue.h"

/** Wrapper placed on q_car_rx by ble_car.c */
typedef struct {
    rc_packet_t pkt;
} car_rx_packet_t;

/** Queue: BLE-received packets waiting for the car task to process */
extern QueueHandle_t q_car_rx;

/** Initialize car task and queues */
void task_car_init(void);

#endif /* __TASK_CAR_H__ */
