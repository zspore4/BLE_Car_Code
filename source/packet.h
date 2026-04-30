/**
 * @file packet.h
 * @brief RC Car BLE packet definitions (shared between controller and car)
 *
 * Packet format: 8 bytes fixed
 *   Byte 0: packet type (rc_packet_type_t)
 *   Byte 1: flags / sub-command
 *   Byte 2: data0 (primary data, e.g. speed %)
 *   Byte 3: data1 (secondary data, e.g. step count high)
 *   Byte 4: data2 (e.g. step count low)
 *   Byte 5: reserved
 *   Byte 6: reserved
 *   Byte 7: checksum (XOR of bytes 0-6)
 */

#ifndef __PACKET_H__
#define __PACKET_H__

#include <stdint.h>
#include <stdbool.h>

#define RC_PACKET_LEN   8u

/* ---- Packet Types (Byte 0) ---- */
typedef enum {
    PKT_DRIVE       = 0x10,   /* speed/direction command            */
    PKT_STEER       = 0x20,   /* steering step command              */
    PKT_AUX         = 0x30,   /* auxiliary outputs (horn/lights)    */
    PKT_PING        = 0x40,   /* connectivity ping                  */
    PKT_ECHO        = 0x41,   /* echo text (BLE validation)         */
    PKT_TELEMETRY   = 0x50,   /* car -> controller telemetry        */
    PKT_ACK         = 0x60,   /* general acknowledgement            */
} rc_packet_type_t;

/* ---- PKT_DRIVE flags (Byte 1) ---- */
#define DRIVE_FLAG_FORWARD  0x01
#define DRIVE_FLAG_REVERSE  0x02
#define DRIVE_FLAG_BRAKE    0x03
#define DRIVE_FLAG_COAST    0x04

/* ---- PKT_STEER flags (Byte 1) ---- */
#define STEER_FLAG_LEFT     0x01
#define STEER_FLAG_RIGHT    0x02
#define STEER_FLAG_CENTER   0x03

/* ---- PKT_AUX flags (Byte 1) bitmask ---- */
#define AUX_FLAG_HEADLIGHTS     (1u << 0)
#define AUX_FLAG_HORN            (1u << 1)
#define AUX_FLAG_BRAKE_LIGHT     (1u << 2)
#define AUX_FLAG_CHIRP           (1u << 3)
#define AUX_FLAG_DISCONNECT_CHIRP (1u << 4)

/* ---- PKT_TELEMETRY sub-types (Byte 1) ---- */
#define TELEM_TOF_WARNING   0x01
#define TELEM_SPEED         0x02
#define TELEM_STATUS        0x03

/* ---- Structured packet view ---- */
typedef struct {
    uint8_t type;       /* rc_packet_type_t  */
    uint8_t flags;      /* sub-command / bitmask */
    uint8_t data0;      /* primary payload   */
    uint8_t data1;      /* secondary payload */
    uint8_t data2;      /* tertiary payload  */
    uint8_t reserved0;
    uint8_t reserved1;
    uint8_t checksum;   /* XOR of bytes 0-6  */
} rc_packet_t;

/**
 * @brief Build a raw 8-byte packet into buf[].
 */
void packet_build(uint8_t *buf,
                  rc_packet_type_t type,
                  uint8_t flags,
                  uint8_t data0,
                  uint8_t data1,
                  uint8_t data2);

/**
 * @brief Parse raw buf[] into pkt. Returns true if checksum valid.
 */
bool packet_parse(const uint8_t *buf, rc_packet_t *pkt);

/**
 * @brief Compute XOR checksum of bytes 0-6.
 */
uint8_t packet_checksum(const uint8_t *buf);

/**
 * @brief Log a packet to the console (for debugging).
 */
void packet_print(const char *prefix, const rc_packet_t *pkt);

#endif /* __PACKET_H__ */
