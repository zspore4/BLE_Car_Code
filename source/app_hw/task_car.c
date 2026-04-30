/**
 * @file task_car.c
 * @brief Car control task: decodes incoming BLE packets, dispatches to
 *        motor/stepper/aux tasks, and handles ToF emergency braking.
 *
 * CLI commands registered here:
 *   car_status          — print BLE + drive state
 *   sim_drive <fwd|rev|brake|coast> <speed%>
 *   sim_steer <left|right|center> [steps]
 *   sim_aux   <horn|headlights|brake> <on|off>
 *   sim_ping            — simulate incoming ping
 *   send_telem          — manually push telemetry to controller
 *   car_aux <item> <on|off>
 *   aux_status          — show all aux output states
 */

#include "task_car.h"
#include "ble_car.h"
#include "task_console.h"
#include "task_spin_dc_motor.h"
#include "task_stepper.h"
#include "task_steer_pot.h"
#include "task_tof.h"
#include "task_aux.h"
#include "packet.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "FreeRTOS_CLI.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

/*---------------------------------------------------------------------------*/
/* Globals                                                                   */
/*---------------------------------------------------------------------------*/
QueueHandle_t q_car_rx = NULL;

/* Last known drive state (for status command) */
static volatile uint8_t  s_last_speed  = 0;
static volatile uint8_t  s_last_dir    = DRIVE_FLAG_FORWARD;
static volatile bool     s_tof_braking = false;

/*---------------------------------------------------------------------------*/
/* Forward declarations                                                      */
/*---------------------------------------------------------------------------*/
static void task_car(void *param);
static void dispatch_drive_packet(const rc_packet_t *pkt);
static void dispatch_steer_packet(const rc_packet_t *pkt);
static void dispatch_aux_packet(const rc_packet_t *pkt);
static void dispatch_ping(void);

/* CLI */
static BaseType_t cli_car_status(char *buf, size_t len, const char *cmd);
static BaseType_t cli_sim_drive(char *buf, size_t len, const char *cmd);
static BaseType_t cli_sim_steer(char *buf, size_t len, const char *cmd);
static BaseType_t cli_sim_aux(char *buf, size_t len, const char *cmd);
static BaseType_t cli_sim_ping(char *buf, size_t len, const char *cmd);
static BaseType_t cli_send_telem(char *buf, size_t len, const char *cmd);
static BaseType_t cli_car_aux(char *buf, size_t len, const char *cmd);
static BaseType_t cli_aux_status(char *buf, size_t len, const char *cmd);

static const CLI_Command_Definition_t xCarStatus   = { "car_status",   "\r\ncar_status\r\n",                        cli_car_status,  0 };
static const CLI_Command_Definition_t xSimDrive    = { "sim_drive",    "\r\nsim_drive <fwd|rev|brake|coast> <0-100>\r\n", cli_sim_drive, 2 };
static const CLI_Command_Definition_t xSimSteer    = { "sim_steer",    "\r\nsim_steer <left|right|center> [angle_deg]\r\n",  cli_sim_steer, -1 };
static const CLI_Command_Definition_t xSimAux      = { "sim_aux",      "\r\nsim_aux <horn|headlights|brake> <on|off>\r\n", cli_sim_aux, 2 };
static const CLI_Command_Definition_t xSimPing     = { "sim_ping",     "\r\nsim_ping\r\n",                          cli_sim_ping,    0 };
static const CLI_Command_Definition_t xSendTelem   = { "send_telem",   "\r\nsend_telem\r\n",                        cli_send_telem,  0 };
static const CLI_Command_Definition_t xCarAux      = { "car_aux",      "\r\ncar_aux headlights|horn|brake|reverse|chirp|disc <on|off>\r\n",           cli_car_aux,     2 };
static const CLI_Command_Definition_t xAuxStatus   = { "aux_status",   "\r\naux_status\r\n",                        cli_aux_status,  0 };

/*---------------------------------------------------------------------------*/
/* Packet dispatch helpers                                                   */
/*---------------------------------------------------------------------------*/
static void dispatch_drive_packet(const rc_packet_t *pkt)
{
    motor_command_t mc;
    mc.duty_cycle = pkt->data0;   /* speed % */
    mc.source     = SRC_BLE;

    /* If ToF is actively braking and direction is forward, block it */
    if (s_tof_braking && pkt->flags == DRIVE_FLAG_FORWARD) {
        mc.mode = MOTOR_BRAKE;
        mc.duty_cycle = 0;
        if (q_motor != NULL) {
            xQueueSendToBack(q_motor, &mc, portMAX_DELAY);
        }
        return;
    }

    s_last_speed = pkt->data0;
    s_last_dir   = pkt->flags;

    switch (pkt->flags) {
        case DRIVE_FLAG_FORWARD: mc.mode = MOTOR_FORWARD; break;
        case DRIVE_FLAG_REVERSE: mc.mode = MOTOR_REVERSE; break;
        case DRIVE_FLAG_BRAKE:   mc.mode = MOTOR_BRAKE;   break;
        case DRIVE_FLAG_COAST:   mc.mode = MOTOR_COAST;   break;
        default:                 mc.mode = MOTOR_BRAKE;   break;
    }

    /* Brake light on when braking or reversing */
    bool brake_on = (mc.mode == MOTOR_BRAKE || mc.mode == MOTOR_REVERSE);
    task_aux_set(AUX_BRAKE_LIGHT, brake_on);

    /* Backup beep on when reversing only */
    task_aux_set(AUX_REVERSE, (mc.mode == MOTOR_REVERSE));

    if (q_motor != NULL) {
        xQueueSendToBack(q_motor, &mc, portMAX_DELAY);
    }
}

/*---------------------------------------------------------------------------*/
static void dispatch_steer_packet(const rc_packet_t *pkt)
{
    /* data0 contains the signed angle (-90 to +90 deg) from the IMU */
    int8_t angle = (int8_t)pkt->data0;
    static int8_t s_last_steer_angle = -127; /* initialize to impossible value */

    /* Hand the target to the closed-loop servo in task_steer_pot.
     * The pot poll loop will drive the stepper to track this angle
     * using potentiometer feedback — no open-loop step counting needed. */
    steer_pot_set_target_angle(angle);

    if (angle != s_last_steer_angle) {
        if (pkt->flags == STEER_FLAG_CENTER || angle == 0) {
            task_print_info("[CAR] Steering to CENTER (Angle 0)");
        } else {
            task_print_info("[CAR] Steering to Angle %d deg", (int)angle);
        }
        s_last_steer_angle = angle;
    }
}

/*---------------------------------------------------------------------------*/
static void dispatch_aux_packet(const rc_packet_t *pkt)
{
    static uint8_t s_last_aux_flags = 0xFF;
    bool headlights = (pkt->flags & AUX_FLAG_HEADLIGHTS) != 0;
    bool horn       = (pkt->flags & AUX_FLAG_HORN)       != 0;

    if (pkt->flags != s_last_aux_flags) {
        task_print_info("[CAR] AUX headlights=%d horn=%d", headlights, horn);
        s_last_aux_flags = pkt->flags;
    }
    task_aux_set(AUX_HEADLIGHTS, headlights);
    task_aux_set(AUX_HORN, horn);
}

/*---------------------------------------------------------------------------*/
static void dispatch_ping(void)
{
    static TickType_t s_last_ping_log = 0;
    TickType_t now = xTaskGetTickCount();

    /* Only log ping once per second to avoid spamming the console */
    if ((now - s_last_ping_log) >= pdMS_TO_TICKS(1000)) {
        task_print_info("[CAR] PING received — sending ACK");
        s_last_ping_log = now;
    }

    uint8_t buf[RC_PACKET_LEN];
    packet_build(buf, PKT_ACK, 0x00, 0x00, 0x00, 0x00);
    ble_car_send_telem(buf);
}

/*---------------------------------------------------------------------------*/
/* Main car task                                                              */
/*---------------------------------------------------------------------------*/
static void task_car(void *param)
{
    (void)param;
    car_rx_packet_t rx;
    tof_response_t  tof_rsp;
    tof_operation_t tof_req;

    /* Periodically poll ToF sensor */
    TickType_t last_tof_check = xTaskGetTickCount();
    const TickType_t TOF_INTERVAL = pdMS_TO_TICKS(100);

#define TOF_BRAKE_MM  457u   /* ~18 inches */

    for (;;)
    {
        /* Process any BLE packets */
        while (xQueueReceive(q_car_rx, &rx, 0) == pdTRUE)
        {
            switch ((rc_packet_type_t)rx.pkt.type)
            {
                case PKT_DRIVE:     dispatch_drive_packet(&rx.pkt); break;
                case PKT_STEER:     dispatch_steer_packet(&rx.pkt); break;
                case PKT_AUX:       dispatch_aux_packet(&rx.pkt);   break;
                case PKT_PING:      dispatch_ping();                 break;
                case PKT_ECHO:
                    task_print_info("[CAR] ECHO: data0=%u data1=%u data2=%u",
                                    rx.pkt.data0, rx.pkt.data1, rx.pkt.data2);
                    break;
                default:
                    task_print_info("[CAR] Unknown packet type 0x%02X", rx.pkt.type);
                    break;
            }
        }

        /* Periodic ToF poll */
        if (q_tof_req != NULL && q_tof_rsp != NULL && (xTaskGetTickCount() - last_tof_check) >= TOF_INTERVAL)
        {
            last_tof_check = xTaskGetTickCount();
            tof_req = TOF_READ;
            if (xQueueSendToBack(q_tof_req, &tof_req, 0) == pdTRUE)
            {
                if (xQueueReceive(q_tof_rsp, &tof_rsp, pdMS_TO_TICKS(50)) == pdTRUE)
                {
                    if (tof_rsp.status == TOF_STATUS_OK)
                    {
                        bool obstacle = (tof_rsp.distance_mm < TOF_BRAKE_MM);
                        if (obstacle && !s_tof_braking)
                        {
                            s_tof_braking = true;
                            task_print_info("[CAR] ToF OBSTACLE at %umm — BRAKING", tof_rsp.distance_mm);

                            /* Force brake */
                            motor_command_t mc;
                            mc.mode       = MOTOR_BRAKE;
                            mc.duty_cycle = 0;
                            mc.source     = SRC_TOF;
                            if (q_motor != NULL) {
                                xQueueSendToBack(q_motor, &mc, portMAX_DELAY);
                            }

                            /* Brake lights on */
                            task_aux_set(AUX_BRAKE_LIGHT, true);

                            /* Send telemetry warning */
                            uint8_t buf[RC_PACKET_LEN];
                            packet_build(buf, PKT_TELEMETRY, TELEM_TOF_WARNING,
                                         (uint8_t)(tof_rsp.distance_mm >> 8),
                                         (uint8_t)(tof_rsp.distance_mm & 0xFF), 0);
                            ble_car_send_telem(buf);
                        }
                        else if (!obstacle && s_tof_braking)
                        {
                            s_tof_braking = false;
                            task_print_info("[CAR] ToF clear (%umm) — resuming", tof_rsp.distance_mm);
                        }
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/*---------------------------------------------------------------------------*/
/* CLI handlers                                                               */
/*---------------------------------------------------------------------------*/
static BaseType_t cli_car_status(char *buf, size_t len, const char *cmd)
{
    (void)cmd;
    const char *dir_str = (s_last_dir == DRIVE_FLAG_FORWARD) ? "FWD" :
                          (s_last_dir == DRIVE_FLAG_REVERSE) ? "REV" :
                          (s_last_dir == DRIVE_FLAG_BRAKE)   ? "BRAKE" : "COAST";
    snprintf(buf, len,
             "BLE connected: %s\r\n"
             "Drive: %s @ %u%%\r\n"
             "ToF braking: %s\r\n",
             ble_car_is_connected() ? "YES" : "NO",
             dir_str, s_last_speed,
             s_tof_braking ? "YES" : "NO");
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_sim_drive(char *buf, size_t len, const char *cmd)
{
    BaseType_t l1, l2;
    const char *p1 = FreeRTOS_CLIGetParameter(cmd, 1, &l1);
    const char *p2 = FreeRTOS_CLIGetParameter(cmd, 2, &l2);

    rc_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type  = PKT_DRIVE;
    pkt.data0 = (uint8_t)atoi(p2);

    if      (strncmp(p1, "fwd",   l1) == 0) pkt.flags = DRIVE_FLAG_FORWARD;
    else if (strncmp(p1, "rev",   l1) == 0) pkt.flags = DRIVE_FLAG_REVERSE;
    else if (strncmp(p1, "brake", l1) == 0) pkt.flags = DRIVE_FLAG_BRAKE;
    else if (strncmp(p1, "coast", l1) == 0) pkt.flags = DRIVE_FLAG_COAST;
    else {
        snprintf(buf, len, "Error: use fwd|rev|brake|coast\r\n");
        return pdFALSE;
    }

    task_print_info("[CAR-SIM] Simulating DRIVE packet");
    dispatch_drive_packet(&pkt);
    memset(buf, 0, len);
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_sim_steer(char *buf, size_t len, const char *cmd)
{
    BaseType_t l1, l2;
    const char *p1 = FreeRTOS_CLIGetParameter(cmd, 1, &l1);
    const char *p2 = FreeRTOS_CLIGetParameter(cmd, 2, &l2);

    rc_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = PKT_STEER;

    /* data0 carries the signed angle (negative=left, positive=right), matching
     * how dispatch_steer_packet() and the real BLE packets work. */
    int deg = (p2 != NULL) ? atoi(p2) : 45;
    int8_t angle;
    if      (strncmp(p1, "left",   l1) == 0) { pkt.flags = STEER_FLAG_LEFT;   angle = -(int8_t)deg; }
    else if (strncmp(p1, "right",  l1) == 0) { pkt.flags = STEER_FLAG_RIGHT;  angle =  (int8_t)deg; }
    else if (strncmp(p1, "center", l1) == 0) { pkt.flags = STEER_FLAG_CENTER; angle = 0; }
    else {
        snprintf(buf, len, "Error: use left|right|center\r\n");
        return pdFALSE;
    }
    pkt.data0 = (uint8_t)angle;

    task_print_info("[CAR-SIM] Simulating STEER packet");
    dispatch_steer_packet(&pkt);
    memset(buf, 0, len);
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_sim_aux(char *buf, size_t len, const char *cmd)
{
    BaseType_t l1, l2;
    const char *p1 = FreeRTOS_CLIGetParameter(cmd, 1, &l1);
    const char *p2 = FreeRTOS_CLIGetParameter(cmd, 2, &l2);

    bool on = (strncmp(p2, "on", l2) == 0);

    rc_packet_t pkt;
    memset(&pkt, 0, sizeof(pkt));
    pkt.type = PKT_AUX;

    if      (strncmp(p1, "horn",       l1) == 0) pkt.flags = on ? AUX_FLAG_HORN       : 0;
    else if (strncmp(p1, "headlights", l1) == 0) pkt.flags = on ? AUX_FLAG_HEADLIGHTS : 0;
    else if (strncmp(p1, "brake",      l1) == 0) pkt.flags = on ? AUX_FLAG_BRAKE_LIGHT: 0;
    else {
        snprintf(buf, len, "Error: use horn|headlights|brake\r\n");
        return pdFALSE;
    }

    task_print_info("[CAR-SIM] Simulating AUX packet");
    dispatch_aux_packet(&pkt);
    memset(buf, 0, len);
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_sim_ping(char *buf, size_t len, const char *cmd)
{
    (void)cmd;
    task_print_info("[CAR-SIM] Simulating PING");
    dispatch_ping();
    memset(buf, 0, len);
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_send_telem(char *buf, size_t len, const char *cmd)
{
    (void)cmd;
    uint8_t raw[RC_PACKET_LEN];
    packet_build(raw, PKT_TELEMETRY, TELEM_STATUS, s_last_speed, s_last_dir, 0);
    bool sent = ble_car_send_telem(raw);
    snprintf(buf, len, "Telemetry %s\r\n", sent ? "sent" : "NOT sent (no connection/CCCD)");
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_car_aux(char *buf, size_t len, const char *cmd)
{
    BaseType_t l1, l2;
    const char *p1 = FreeRTOS_CLIGetParameter(cmd, 1, &l1);
    const char *p2 = FreeRTOS_CLIGetParameter(cmd, 2, &l2);
    bool on = (strncmp(p2, "on", l2) == 0);

    if      (strncmp(p1, "headlights", l1) == 0) task_aux_set(AUX_HEADLIGHTS, on);
    else if (strncmp(p1, "horn",       l1) == 0) task_aux_set(AUX_HORN, on);
    else if (strncmp(p1, "brake",      l1) == 0) task_aux_set(AUX_BRAKE_LIGHT, on);
    else if (strncmp(p1, "reverse",    l1) == 0) task_aux_set(AUX_REVERSE, on);
    else if (strncmp(p1, "chirp",      l1) == 0) task_aux_set(AUX_CHIRP, true);
    else if (strncmp(p1, "disc",       l1) == 0) task_aux_set(AUX_DISCONNECT_CHIRP, true);
    else {
        snprintf(buf, len, "Error: use headlights|horn|brake|reverse|chirp|disc\r\n");
        return pdFALSE;
    }

    snprintf(buf, len, "OK\r\n");
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
static BaseType_t cli_aux_status(char *buf, size_t len, const char *cmd)
{
    (void)cmd;
    snprintf(buf, len,
             "Headlights: %s\r\nHorn:       %s\r\nBrake light:%s\r\nReverse:    %s\r\n",
             task_aux_get(AUX_HEADLIGHTS)  ? "ON" : "OFF",
             task_aux_get(AUX_HORN)        ? "ON" : "OFF",
             task_aux_get(AUX_BRAKE_LIGHT) ? "ON" : "OFF",
             task_aux_get(AUX_REVERSE)     ? "ON" : "OFF");
    return pdFALSE;
}

/*---------------------------------------------------------------------------*/
/* Public init                                                                */
/*---------------------------------------------------------------------------*/
void task_car_init(void)
{
    q_car_rx = xQueueCreate(8, sizeof(car_rx_packet_t));
    configASSERT(q_car_rx != NULL);

    FreeRTOS_CLIRegisterCommand(&xCarStatus);
    FreeRTOS_CLIRegisterCommand(&xSimDrive);
    FreeRTOS_CLIRegisterCommand(&xSimSteer);
    FreeRTOS_CLIRegisterCommand(&xSimAux);
    FreeRTOS_CLIRegisterCommand(&xSimPing);
    FreeRTOS_CLIRegisterCommand(&xSendTelem);
    FreeRTOS_CLIRegisterCommand(&xCarAux);
    FreeRTOS_CLIRegisterCommand(&xAuxStatus);

    xTaskCreate(task_car,
                "Task_Car",
                2048,
                NULL,
                configMAX_PRIORITIES - 3,
                NULL);
}
