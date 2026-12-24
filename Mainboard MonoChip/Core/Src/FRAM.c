#include "FRAM.h"

static int range_ok(uint32_t address, uint32_t size) {
    return address <= FRAM_MEMORY_SIZE && size <= FRAM_MEMORY_SIZE - address;
}
HAL_StatusTypeDef FRAM_Init(I2C_HandleTypeDef *bus) {
    return HAL_I2C_IsDeviceReady(bus, FRAM_I2C_ADDRESS << 1, 3, 200);
}
static HAL_StatusTypeDef transfer(I2C_HandleTypeDef *bus, uint32_t address,
                                  uint8_t *data, uint32_t size, int write) {
    if (!range_ok(address, size) || (!data && size)) return HAL_ERROR;
    while (size) {
        uint32_t n = 0x10000UL - (address & 0xFFFFUL);
        if (n > size) n = size;
        if (n > 256U) n = 256U;
        uint16_t device = (uint16_t)((FRAM_I2C_ADDRESS | ((address >> 16) & 1U)) << 1);
        HAL_StatusTypeDef result = write
            ? HAL_I2C_Mem_Write(bus, device, (uint16_t)address, I2C_MEMADD_SIZE_16BIT, data, (uint16_t)n, 200)
            : HAL_I2C_Mem_Read(bus, device, (uint16_t)address, I2C_MEMADD_SIZE_16BIT, data, (uint16_t)n, 200);
        if (result != HAL_OK) return result;
        address += n; data += n; size -= n;
    }
    return HAL_OK;
}
HAL_StatusTypeDef FRAM_WriteData(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, const uint8_t *data, uint32_t size) {
    HAL_StatusTypeDef result = transfer(bus, address, (uint8_t *)data, size, 1);
    if (result == HAL_OK && meta) FRAM_UpdateMetadata(meta, address, size);
    return result;
}
HAL_StatusTypeDef FRAM_ReadData(I2C_HandleTypeDef *bus, uint32_t address, uint8_t *data, uint32_t size) {
    return transfer(bus, address, data, size, 0);
}
HAL_StatusTypeDef FRAM_WriteVerified(I2C_HandleTypeDef *bus, uint32_t address, const void *source, uint32_t size) {
    uint8_t check[64];
    const uint8_t *data = source;
    if (!range_ok(address, size) || (!data && size)) return HAL_ERROR;
    while (size) {
        uint32_t n = size > sizeof(check) ? sizeof(check) : size;
        HAL_StatusTypeDef status = FRAM_WriteData(bus, NULL, address, data, n);
        if (status != HAL_OK) return status;
        status = FRAM_ReadData(bus, address, check, n);
        if (status != HAL_OK) return status;
        if (memcmp(check, data, n)) return HAL_ERROR;
        address += n; data += n; size -= n;
    }
    return HAL_OK;
}
HAL_StatusTypeDef FRAM_WriteByte(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, uint8_t value) { return FRAM_WriteData(bus, meta, address, &value, 1); }
HAL_StatusTypeDef FRAM_ReadByte(I2C_HandleTypeDef *bus, uint32_t address, uint8_t *value) { return FRAM_ReadData(bus, address, value, 1); }
HAL_StatusTypeDef FRAM_WriteStruct(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, const void *data, size_t size) { return FRAM_WriteData(bus, meta, address, data, size); }
HAL_StatusTypeDef FRAM_ReadStruct(I2C_HandleTypeDef *bus, uint32_t address, void *data, size_t size) { return FRAM_ReadData(bus, address, data, size); }
HAL_StatusTypeDef FRAM_WriteFloat(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, float value) { return FRAM_WriteData(bus, meta, address, (const uint8_t *)&value, sizeof(value)); }
HAL_StatusTypeDef FRAM_ReadFloat(I2C_HandleTypeDef *bus, uint32_t address, float *value) { return FRAM_ReadData(bus, address, (uint8_t *)value, sizeof(*value)); }
HAL_StatusTypeDef FRAM_EraseData(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, uint32_t size) {
    uint8_t erased[64]; memset(erased, 0xFF, sizeof(erased));
    if (!range_ok(address, size)) return HAL_ERROR;
    while (size) {
        uint32_t n = size > sizeof(erased) ? sizeof(erased) : size;
        HAL_StatusTypeDef status = FRAM_WriteData(bus, NULL, address, erased, n);
        if (status != HAL_OK) return status;
        address += n; size -= n;
    }
    if (meta) FRAM_UpdateMetadata(meta, address, 0);
    return HAL_OK;
}
HAL_StatusTypeDef FRAM_Format(I2C_HandleTypeDef *bus, FRAM_Metadata *meta) {
    (void)bus; if (meta) FRAM_InitMetadata(meta); return HAL_OK;
}
uint32_t FRAM_GetTotalMemorySize(void) { return FRAM_MEMORY_SIZE; }
void FRAM_InitMetadata(FRAM_Metadata *meta) { memset(meta, 0, sizeof(*meta)); meta->memoryAvailable = FRAM_MEMORY_SIZE; }
void FRAM_UpdateMetadata(FRAM_Metadata *meta, uint32_t address, uint32_t size) {
    if (meta && range_ok(address, size)) {
        meta->lastSavedAddress = address; meta->nextFreeAddress = address + size;
        meta->memoryAvailable = FRAM_MEMORY_SIZE - meta->nextFreeAddress;
    }
}
uint32_t FRAM_Crc32(const void *data, size_t size) {
    uint32_t crc = 0xFFFFFFFFU; const uint8_t *p = data;
    while (size--) {
        crc ^= *p++;
        for (unsigned i = 0; i < 8; ++i) crc = (crc >> 1) ^ ((0U - (crc & 1U)) & 0xEDB88320U);
    }
    return ~crc;
}
int FRAM_JournalLoad(I2C_HandleTypeDef *bus, uint32_t base, uint32_t magic, void *state, size_t size) {
    uint32_t record[64]; int found = 0, damaged = 0; uint32_t latest = 0;
    if (size < 16 || size > sizeof(record) || (size % 4) || !range_ok(base, 2U * size)) return -1;
    for (uint32_t slot = 0; slot < 2; ++slot) {
        if (FRAM_ReadData(bus, base + slot * size, (uint8_t *)record, size) != HAL_OK) return -1;
        if (record[0] != magic) continue;
        damaged = 1;
        if (record[1] != 1 || record[size / 4 - 1] != FRAM_Crc32(record, size - 4)) continue;
        if (!found || (int32_t)(record[2] - latest) > 0) {
            memcpy(state, record, size); latest = record[2]; found = 1;
        }
    }
    return found ? 1 : damaged ? -1 : 0;
}
HAL_StatusTypeDef FRAM_JournalSave(I2C_HandleTypeDef *bus, uint32_t base, void *state, size_t size) {
    if (size < 16 || size > 256 || size % 4 || !range_ok(base, 2U * size)) return HAL_ERROR;
    uint32_t *words = state;
    ++words[2]; words[size / 4 - 1] = FRAM_Crc32(state, size - 4);
    return FRAM_WriteVerified(bus, base + (words[2] & 1U) * size, state, size);
}
