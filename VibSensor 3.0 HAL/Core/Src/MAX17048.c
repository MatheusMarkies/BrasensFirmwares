/*
 * MAX17048.c
 *
 *  Created on: Jun 12, 2024
 *      Author: Matheus Markies
 */


#include "MAX17048.h"
#include "SensorMeasurements.h"

HAL_StatusTypeDef MAX17048_Init(I2C_HandleTypeDef *hi2c) {
    uint16_t config = 0x971C;
    return MAX17048_WriteRegister(hi2c, MAX17048_REG_CONFIG, config);
}

HAL_StatusTypeDef MAX17048_ReadVoltage(I2C_HandleTypeDef *hi2c, uint16_t *voltage) {
    return MAX17048_ReadRegister(hi2c, MAX17048_REG_VCELL, voltage);
}

HAL_StatusTypeDef MAX17048_ReadSOC(I2C_HandleTypeDef *hi2c, uint16_t *soc) {
    return MAX17048_ReadRegister(hi2c, MAX17048_REG_SOC, soc);
}
HAL_StatusTypeDef MAX17048_ReadSOCPercent(I2C_HandleTypeDef *hi2c, float *percent) {
    uint16_t raw;
    if(!percent || MAX17048_ReadSOC(hi2c,&raw)!=HAL_OK) return HAL_ERROR;
    return Sensor_SocPercent(raw,percent) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef MAX17048_WriteRegister(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t value) {
    uint8_t data[3];
    data[0] = reg;
    data[1] = (value >> 8) & 0xFF;
    data[2] = value & 0xFF;

    return HAL_I2C_Master_Transmit(hi2c, MAX17048_I2C_ADDRESS, data, 3, 200);
}

HAL_StatusTypeDef MAX17048_ReadRegister(I2C_HandleTypeDef *hi2c, uint8_t reg, uint16_t *value) {
    uint8_t data[2];
    HAL_StatusTypeDef status;

    if(!value) return HAL_ERROR;
    status = HAL_I2C_Mem_Read(hi2c, MAX17048_I2C_ADDRESS, reg, I2C_MEMADD_SIZE_8BIT, data, 2, 200);
    if (status == HAL_OK) {
        *value = (data[0] << 8) | data[1];
    }
    return status;
}
