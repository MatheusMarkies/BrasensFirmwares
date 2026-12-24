#ifndef BRASENS_SENSOR_TIME_H
#define BRASENS_SENSOR_TIME_H
#include "stm32l0xx_hal.h"
#include "SensorPowerPolicy.h"
int SensorTime_InitRtc(RTC_HandleTypeDef *rtc);
int SensorTime_Init(RTC_HandleTypeDef *rtc,IWDG_HandleTypeDef *watchdog);
uint32_t SensorTime_NowMs(void);
uint32_t SensorTime_LsiHz(void);
int SensorTime_RtcReady(void);
/* Persistent calendar/subsecond units for interval journals across MCU resets.
 * One unit is (AsynchPrediv+1) LSI cycles, not a UTC millisecond. */
int SensorTime_RtcUnits(uint64_t *units);
extern volatile uint32_t sensorTimeDiagnostics[4];
#endif
