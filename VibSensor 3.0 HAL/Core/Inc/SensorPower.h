#ifndef BRASENS_SENSOR_POWER_H
#define BRASENS_SENSOR_POWER_H
#include "SensorTime.h"
typedef enum { SENSOR_POWER_IDLE=1,SENSOR_POWER_RETRY,SENSOR_POWER_ASSOCIATION,
    SENSOR_POWER_CAPTURE_DUE,SENSOR_POWER_FAULT } SensorPowerReason;
void SensorPower_Init(RTC_HandleTypeDef *rtc,IWDG_HandleTypeDef *watchdog);
void SensorPower_IdleUntil(uint32_t deadline,SensorPowerReason reason);
void SensorPower_WaitForInterrupt(void);
void SensorPower_RadioEvent(void);
void SensorPower_RadioConsumed(void);
void SensorPower_RtcEvent(void);
void Enter_Sleep_Mode(uint16_t seconds);
extern volatile uint32_t powerDiagnostics[10];
#endif
