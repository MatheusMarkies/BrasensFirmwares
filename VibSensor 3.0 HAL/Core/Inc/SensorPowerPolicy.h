#ifndef BRASENS_SENSOR_POWER_POLICY_H
#define BRASENS_SENSOR_POWER_POLICY_H
#include <stdint.h>

#ifndef BRASENS_SENSOR_LOWPOWER
#define BRASENS_SENSOR_LOWPOWER 1
#endif
#ifndef BRASENS_SENSOR_DEBUG
#define BRASENS_SENSOR_DEBUG 1
#endif
#ifndef BRASENS_SENSOR_STOP_MAX_MS
/* Keep the original watchdog timeout. Its conservative half-period budget is
 * 136 ms at the specified 60 kHz LSI limit; 130 ms reduces needless wake-ups. */
#define BRASENS_SENSOR_STOP_MAX_MS 130U
#endif
#define SENSOR_STOP_MIN_MS 5U
#define SENSOR_IWDG_FASTEST_HZ 60000U

/* All scheduled intervals are shorter than INT32_MAX milliseconds. */
static inline uint32_t SensorDeadline_Remaining(uint32_t now,uint32_t due) {
    int32_t remaining=(int32_t)(due-now);
    return remaining>0?(uint32_t)remaining:0U;
}
static inline uint32_t SensorDeadline_Earlier(uint32_t now,uint32_t first,uint32_t second) {
    return SensorDeadline_Remaining(now,first)<=SensorDeadline_Remaining(now,second)?first:second;
}
/* Half of the shortest watchdog period leaves room for clock/bus recovery. */
static inline uint32_t SensorPower_StopBudget(uint32_t prescalerCode,uint32_t reload) {
    if(prescalerCode>6U || reload>4095U)return 0;
    uint32_t minimumMs=((reload+1U)*(4U<<prescalerCode)*1000U)/SENSOR_IWDG_FASTEST_HZ;
    return minimumMs/2U;
}
/* WUTR holds N-1; round down so a wake-up never extends the requested slice. */
static inline int SensorPower_WakeCounter(uint32_t milliseconds,uint32_t lsiHz,uint16_t *counter) {
    if(!counter || lsiHz<24000U || lsiHz>60000U)return 0;
    uint64_t cycles=((uint64_t)milliseconds*lsiHz)/16000U;
    if(!cycles || cycles>65536U)return 0;
    *counter=(uint16_t)(cycles-1U);return 1;
}
/* BCD calendar snapshot expressed in RTC subsecond units, from 2000-01-01.
 * The supported RTC calendar ends in 2099; a backward clock is a fault. */
static inline int SensorTime_DecodeRtc(uint32_t tr,uint32_t dr,uint32_t subsecond,
        uint32_t synchronousDivider,uint64_t *units) {
    if(!units || !synchronousDivider || synchronousDivider>32768U || subsecond>=synchronousDivider)return 0;
    uint32_t s1=tr&15U,m1=(tr>>8)&15U,h1=(tr>>16)&15U;
    uint32_t d1=dr&15U,mo1=(dr>>8)&15U,y1=(dr>>16)&15U;
    if(s1>9U||m1>9U||h1>9U||d1>9U||mo1>9U||y1>9U||((dr>>20)&15U)>9U||(tr&(1U<<22)))return 0;
    uint32_t seconds=s1+10U*((tr>>4)&7U),minutes=m1+10U*((tr>>12)&7U);
    uint32_t hours=h1+10U*((tr>>20)&3U),day=d1+10U*((dr>>4)&3U);
    uint32_t month=mo1+10U*((dr>>12)&1U),year=y1+10U*((dr>>20)&15U);
    static const uint16_t beforeMonth[12]={0,31,59,90,120,151,181,212,243,273,304,334};
    static const uint8_t daysInMonth[12]={31,28,31,30,31,30,31,31,30,31,30,31};
    if(seconds>59U||minutes>59U||hours>23U||!month||month>12U||!day||year>99U)return 0;
    uint32_t leap=(year%4U)==0U;
    if(day>(uint32_t)daysInMonth[month-1U]+(month==2U?leap:0U))return 0;
    uint32_t days=year*365U+(year+3U)/4U+beforeMonth[month-1U]+day-1U;
    if(month>2U)days+=leap;
    uint64_t totalSeconds=(uint64_t)days*86400U+hours*3600U+minutes*60U+seconds;
    *units=totalSeconds*synchronousDivider+(synchronousDivider-1U-subsecond);
    return 1;
}
#endif
