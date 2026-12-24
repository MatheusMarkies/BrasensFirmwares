#ifndef DELIVERY_PROTOCOL_H
#define DELIVERY_PROTOCOL_H
#include "BrasensFirmware.h"
#include "FRAM.h"
#include <math.h>
#define DELIVERY_ACK_SIZE 8U
#define DELIVERY_VERSION 1U
_Static_assert(sizeof(Transmission_VibrationPackage) == 252, "LoRa V layout changed");
_Static_assert(sizeof(Transmission_Data) == 48, "LoRa D layout changed");
static inline int Delivery_KeyValid(const char key[6]) {
    if (key[5] != 0) return 0;
    for (unsigned i = 0; i < 5; ++i)
        if (!((key[i] >= '0' && key[i] <= '9') || (key[i] >= 'A' && key[i] <= 'Z') ||
              (key[i] >= 'a' && key[i] <= 'z') || key[i] == '_' || key[i] == '-')) return 0;
    return 1;
}
static inline uint16_t Delivery_Length(char type) {
    return type == 'V' ? sizeof(Transmission_VibrationPackage) : type == 'D' ? sizeof(Transmission_Data) : 0;
}
static inline int Delivery_Valid(const void *bytes, uint16_t length) {
    const char *p = bytes;
    if (!p || length != Delivery_Length(p[0]) || !length) return 0;
    if (p[0] == 'V') {
        uint16_t start, end;
        memcpy(&start, p + 8, sizeof(start)); memcpy(&end, p + 10, sizeof(end));
        return Delivery_KeyValid(p + 1) && p[7] && start < SAMPLES &&
            start % TRANSMISSION_DATA_PACKAGE == 0 && end > start && end <= SAMPLES &&
            end == (start + TRANSMISSION_DATA_PACKAGE < SAMPLES ? start + TRANSMISSION_DATA_PACKAGE : SAMPLES);
    }
    Transmission_Data d; memcpy(&d, bytes, sizeof(d));
    if (!Delivery_KeyValid(d.key) || !d.acquisitionTag || d.total_samples != SAMPLES || !d.sample_rate ||
        !isfinite(d.sensitivity) || d.sensitivity <= 0 || !isfinite(d.temperature) || !isfinite(d.battery)) return 0;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(d.rms_accel[i]) || d.rms_accel[i] < 0 || !isfinite(d.rms_vel[i]) || d.rms_vel[i] < 0) return 0;
    return 1;
}
/* ACK binds the receipt to all bytes of the packet, including acquisitionTag.
 * Legacy single-byte 'A' is deliberately not accepted. */
static inline void Delivery_MakeAck(uint8_t ack[DELIVERY_ACK_SIZE], const void *packet, uint16_t length) {
    uint32_t crc = FRAM_Crc32(packet, length);
    ack[0] = 'A'; ack[1] = DELIVERY_VERSION; ack[2] = (uint8_t)length; ack[3] = (uint8_t)(length >> 8);
    for (unsigned i = 0; i < 4; ++i) ack[4+i] = (uint8_t)(crc >> (8*i));
}
static inline int Delivery_AckMatches(const uint8_t *ack, uint16_t received, const void *packet, uint16_t length) {
    uint8_t expected[DELIVERY_ACK_SIZE]; Delivery_MakeAck(expected, packet, length);
    return received == sizeof(expected) && memcmp(ack, expected, sizeof(expected)) == 0;
}
/* R asks for a replay of this acquisition after the receiver lost its queue.
 * It is bound to the in-flight packet, and must never count as a durable ACK. */
static inline void Delivery_MakeReplay(uint8_t reply[DELIVERY_ACK_SIZE], const void *packet, uint16_t length) {
    Delivery_MakeAck(reply, packet, length); reply[0] = 'R';
}
static inline int Delivery_ReplayMatches(const uint8_t *reply, uint16_t received, const void *packet, uint16_t length) {
    uint8_t expected[DELIVERY_ACK_SIZE]; Delivery_MakeReplay(expected, packet, length);
    return received == sizeof(expected) && memcmp(reply, expected, sizeof(expected)) == 0;
}
#endif
