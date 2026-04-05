/**
 * @file packet.c
 * @brief RC Car BLE packet encode/decode (shared between controller and car)
 */

#include "packet.h"
#include "task_console.h"
#include <stdio.h>
#include <string.h>

/*---------------------------------------------------------------------------*/
uint8_t packet_checksum(const uint8_t *buf)
{
    uint8_t cs = 0;
    for (int i = 0; i < 7; i++) {
        cs ^= buf[i];
    }
    return cs;
}

/*---------------------------------------------------------------------------*/
void packet_build(uint8_t *buf,
                  rc_packet_type_t type,
                  uint8_t flags,
                  uint8_t data0,
                  uint8_t data1,
                  uint8_t data2)
{
    buf[0] = (uint8_t)type;
    buf[1] = flags;
    buf[2] = data0;
    buf[3] = data1;
    buf[4] = data2;
    buf[5] = 0x00;
    buf[6] = 0x00;
    buf[7] = packet_checksum(buf);
}

/*---------------------------------------------------------------------------*/
bool packet_parse(const uint8_t *buf, rc_packet_t *pkt)
{
    uint8_t cs = packet_checksum(buf);
    if (cs != buf[7]) {
        return false;
    }
    pkt->type      = buf[0];
    pkt->flags     = buf[1];
    pkt->data0     = buf[2];
    pkt->data1     = buf[3];
    pkt->data2     = buf[4];
    pkt->reserved0 = buf[5];
    pkt->reserved1 = buf[6];
    pkt->checksum  = buf[7];
    return true;
}

/*---------------------------------------------------------------------------*/
void packet_print(const char *prefix, const rc_packet_t *pkt)
{
    const char *type_str = "UNKNOWN";
    switch ((rc_packet_type_t)pkt->type) {
        case PKT_DRIVE:     type_str = "DRIVE";     break;
        case PKT_STEER:     type_str = "STEER";     break;
        case PKT_AUX:       type_str = "AUX";       break;
        case PKT_PING:      type_str = "PING";       break;
        case PKT_ECHO:      type_str = "ECHO";       break;
        case PKT_TELEMETRY: type_str = "TELEMETRY"; break;
        case PKT_ACK:       type_str = "ACK";       break;
        default: break;
    }
    task_print_info("%s [%s] flags=0x%02X d0=%u d1=%u d2=%u cs=0x%02X",
                    prefix, type_str,
                    pkt->flags, pkt->data0, pkt->data1, pkt->data2,
                    pkt->checksum);
}
