/*
 * BrasensFirmware.h
 *
 *  Created on: Jun 12, 2024
 *      Author: Matheus Markies
 */


#ifndef SRC_BRASENSCOMMONS_H_
#define SRC_BRASENSCOMMONS_H_

#include <stdint.h>
#include <string.h>

#define DATA_TRANSMISSION_PERIOD 350
#define TRANSMISSION_DATA_PACKAGE 40
#define SAMPLES 4096 

typedef struct {
	int16_t x;
	int16_t y;
	int16_t z;
} VibrationRaw;

typedef struct{
    char type;  // 'D' para Data
    char key[6];
    uint8_t acquisitionTag; /* occupies the former ABI padding byte */
    float rms_accel[3];
    float rms_vel[3];
    float temperature;
    float battery;
    uint16_t sample_rate;
    uint16_t total_samples;
    float sensitivity;
} Transmission_Data;

typedef struct{
    char type;  // 'V' para VibrationPackage
    char key[6];
    uint8_t acquisitionTag; /* occupies the former ABI padding byte */
    uint16_t start;
    uint16_t end;
    VibrationRaw dataPackage[TRANSMISSION_DATA_PACKAGE];
} Transmission_VibrationPackage;

static inline Transmission_Data defaultTransmissionData() {
    Transmission_Data data = {0};
    data.type = 'D';
    memcpy(data.key, "00000", 6);
    for (int i = 0; i < 3; i++) {
        data.rms_accel[i] = 0.0f;
        data.rms_vel[i] = 0.0f;
    }
    data.temperature = 0.0f;
    data.battery = 0.0f;
    return data;
}

static inline Transmission_VibrationPackage defaultTransmissionVibrationPackage() {
    Transmission_VibrationPackage vib = {0};
    vib.type = 'V';
    memcpy(vib.key, "00000", 6);
    vib.start = 0;
    vib.end = 0;
    for (int i = 0; i < TRANSMISSION_DATA_PACKAGE; i++) {
        vib.dataPackage[i].x = 0;
        vib.dataPackage[i].y = 0;
        vib.dataPackage[i].z = 0;
    }
    return vib;
}

#endif /* SRC_BRASENSCOMMONS_H_ */
