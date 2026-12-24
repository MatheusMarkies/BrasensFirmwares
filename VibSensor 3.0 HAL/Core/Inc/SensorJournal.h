#ifndef SENSOR_JOURNAL_H
#define SENSOR_JOURNAL_H
#include "DeliveryProtocol.h"
#define SENSOR_JOURNAL_MAGIC 0x53465232UL
#define SENSOR_JOURNAL_BASE (FRAM_MEMORY_SIZE - 512UL)
#define SENSOR_PACKET_COUNT ((SAMPLES + TRANSMISSION_DATA_PACKAGE - 1) / TRANSMISSION_DATA_PACKAGE)
#define SENSOR_CRC_BASE (SAMPLES * sizeof(VibrationRaw))
typedef struct {
    uint32_t magic, version, generation, pending, nextPacket, acquisitionSequence;
    Transmission_Data summary;
    uint8_t reserved[180];
    uint32_t crc;
} SensorJournal;
_Static_assert(sizeof(SensorJournal) == 256, "Sensor journal layout");
_Static_assert(SENSOR_CRC_BASE + SENSOR_PACKET_COUNT * 4 < SENSOR_JOURNAL_BASE, "Sensor storage overlap");
static inline int SensorJournal_Init(I2C_HandleTypeDef *bus, SensorJournal *state) {
    memset(state, 0, sizeof(*state));
    int result = FRAM_JournalLoad(bus, SENSOR_JOURNAL_BASE, SENSOR_JOURNAL_MAGIC, state, sizeof(*state));
    if (result < 0) return 0;
    if (!result) {
        state->magic = SENSOR_JOURNAL_MAGIC; state->version = 1;
        if (FRAM_JournalSave(bus, SENSOR_JOURNAL_BASE, state, sizeof(*state)) != HAL_OK) return 0;
    }
    return state->pending <= 1 && state->nextPacket <= SENSOR_PACKET_COUNT + 1 &&
        (!state->pending || (state->nextPacket <= SENSOR_PACKET_COUNT && Delivery_Valid(&state->summary, sizeof(state->summary))));
}
static inline int SensorJournal_Save(I2C_HandleTypeDef *bus, SensorJournal *state) {
    return FRAM_JournalSave(bus, SENSOR_JOURNAL_BASE, state, sizeof(*state)) == HAL_OK;
}
static inline int SensorJournal_ReadPacket(I2C_HandleTypeDef *bus, const SensorJournal *state, Transmission_VibrationPackage *packet) {
    memset(packet, 0, sizeof(*packet));
    packet->type = 'V'; memcpy(packet->key, state->summary.key, sizeof(packet->key));
    packet->acquisitionTag = state->summary.acquisitionTag;
    packet->start = state->nextPacket * TRANSMISSION_DATA_PACKAGE;
    packet->end = packet->start + TRANSMISSION_DATA_PACKAGE;
    if (packet->end > SAMPLES) packet->end = SAMPLES;
    if (!state->pending || state->nextPacket >= SENSOR_PACKET_COUNT) return 0;
    uint32_t bytes = (packet->end - packet->start) * sizeof(VibrationRaw), expected;
    if (FRAM_ReadData(bus, packet->start * sizeof(VibrationRaw), (uint8_t *)packet->dataPackage, bytes) != HAL_OK ||
        FRAM_ReadStruct(bus, SENSOR_CRC_BASE + state->nextPacket * sizeof(uint32_t), &expected, sizeof(expected)) != HAL_OK) return 0;
    return expected == FRAM_Crc32(packet->dataPackage, bytes);
}
static inline int SensorJournal_Acknowledge(I2C_HandleTypeDef *bus, SensorJournal *state) {
    if (!state->pending || state->nextPacket > SENSOR_PACKET_COUNT) return 0;
    ++state->nextPacket;
    if (state->nextPacket > SENSOR_PACKET_COUNT) state->pending = 0;
    return SensorJournal_Save(bus, state);
}
static inline int SensorJournal_Replay(I2C_HandleTypeDef *bus, SensorJournal *state) {
    if (!state->pending) return 0;
    state->nextPacket = 0;
    return SensorJournal_Save(bus, state);
}
#endif
