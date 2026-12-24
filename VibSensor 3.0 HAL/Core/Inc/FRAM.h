#ifndef INC_FRAM_H_
#define INC_FRAM_H_
#include "stm32l0xx.h"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* MB85RC1MT, A1=A2=0. A16 belongs to the I2C device address. */
#define FRAM_I2C_ADDRESS 0x50U
#define FRAM_MEMORY_SIZE 131072UL
#define FRAM_OK 0
#define FRAM_ERROR -1
#define FRAM_MB85RC04 512
#define FRAM_MB85RC16 2048
#define FRAM_MB85RC64T 8192
#define FRAM_MB85RC64V 8192
#define FRAM_MB85RC128A 16384
#define FRAM_MB85RC256V 32768
#define FRAM_MB85RC512T 65536
#define FRAM_MB85RC1MT 131072

typedef struct {
    uint32_t lastSavedAddress, nextFreeAddress, memoryAvailable;
} FRAM_Metadata;
HAL_StatusTypeDef FRAM_Init(I2C_HandleTypeDef *bus);
HAL_StatusTypeDef FRAM_WriteData(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, const uint8_t *data, uint32_t size);
HAL_StatusTypeDef FRAM_ReadData(I2C_HandleTypeDef *bus, uint32_t address, uint8_t *data, uint32_t size);
HAL_StatusTypeDef FRAM_WriteVerified(I2C_HandleTypeDef *bus, uint32_t address, const void *data, uint32_t size);
HAL_StatusTypeDef FRAM_WriteByte(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, uint8_t value);
HAL_StatusTypeDef FRAM_ReadByte(I2C_HandleTypeDef *bus, uint32_t address, uint8_t *value);
HAL_StatusTypeDef FRAM_WriteStruct(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, const void *data, size_t size);
HAL_StatusTypeDef FRAM_ReadStruct(I2C_HandleTypeDef *bus, uint32_t address, void *data, size_t size);
HAL_StatusTypeDef FRAM_WriteFloat(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, float value);
HAL_StatusTypeDef FRAM_ReadFloat(I2C_HandleTypeDef *bus, uint32_t address, float *value);
HAL_StatusTypeDef FRAM_EraseData(I2C_HandleTypeDef *bus, FRAM_Metadata *meta, uint32_t address, uint32_t size);
HAL_StatusTypeDef FRAM_Format(I2C_HandleTypeDef *bus, FRAM_Metadata *meta);
uint32_t FRAM_GetTotalMemorySize(void);
void FRAM_InitMetadata(FRAM_Metadata *meta);
void FRAM_UpdateMetadata(FRAM_Metadata *meta, uint32_t address, uint32_t size);
uint32_t FRAM_Crc32(const void *data, size_t size);
/* Journal records: magic/version/generation first, CRC32 last; max 256 bytes.
 * Load: 1=valid, 0=unformatted, -1=I/O or damaged existing journal.
 * Save writes the alternate record; caller must restore RAM state on failure. */
int FRAM_JournalLoad(I2C_HandleTypeDef *bus, uint32_t base, uint32_t magic, void *state, size_t size);
HAL_StatusTypeDef FRAM_JournalSave(I2C_HandleTypeDef *bus, uint32_t base, void *state, size_t size);
#endif
