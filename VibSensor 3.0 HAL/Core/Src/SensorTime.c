#include "SensorTime.h"

static RTC_HandleTypeDef *timeRtc;
static uint64_t originUnits,lastUnits;
static uint32_t originMs,lastMs,lastHalMs,lsiHz=LSI_VALUE;
static uint8_t ready;
volatile uint32_t sensorTimeDiagnostics[4]; /* ready, calibrated Hz, failures, now ms */

static int SensorTime_Snapshot(uint64_t *units) {
    if(!timeRtc || !__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY))return 0;
    /* BYPSHAD reads are consistent only if no subsecond rollover intervened. */
    for(unsigned attempt=0;attempt<4U;++attempt) {
        uint32_t first=timeRtc->Instance->SSR;
        uint32_t time=timeRtc->Instance->TR,date=timeRtc->Instance->DR;
        uint32_t second=timeRtc->Instance->SSR;
        if(second<=first && SensorTime_DecodeRtc(time,date,second,timeRtc->Init.SynchPrediv+1U,units))return 1;
    }
    return 0;
}
int SensorTime_InitRtc(RTC_HandleTypeDef *rtc) {
    if(!rtc)return 0;
#if BRASENS_SENSOR_LOWPOWER
    RCC_PeriphCLKInitTypeDef clock={0};
    HAL_PWR_EnableBkUpAccess();
    clock.PeriphClockSelection=RCC_PERIPHCLK_RTC;clock.RTCClockSelection=RCC_RTCCLKSOURCE_LSI;
    if(HAL_RCCEx_PeriphCLKConfig(&clock)!=HAL_OK)return 0;
    rtc->Instance=RTC;rtc->Init.HourFormat=RTC_HOURFORMAT_24;
    rtc->Init.AsynchPrediv=127;rtc->Init.SynchPrediv=(LSI_VALUE/128U)-1U;
    rtc->Init.OutPut=RTC_OUTPUT_DISABLE;rtc->Init.OutPutRemap=RTC_OUTPUT_REMAP_NONE;
    rtc->Init.OutPutPolarity=RTC_OUTPUT_POLARITY_HIGH;rtc->Init.OutPutType=RTC_OUTPUT_TYPE_OPENDRAIN;
    if(HAL_RTC_Init(rtc)!=HAL_OK)return 0;
    if(HAL_RTCEx_BKUPRead(rtc,RTC_BKP_DR0)!=0x4C503031U) {
        RTC_TimeTypeDef time={0};RTC_DateTypeDef date={0};
        date.Year=0;date.Month=RTC_MONTH_JANUARY;date.Date=1;date.WeekDay=RTC_WEEKDAY_SATURDAY;
        if(HAL_RTC_SetTime(rtc,&time,RTC_FORMAT_BIN)!=HAL_OK||HAL_RTC_SetDate(rtc,&date,RTC_FORMAT_BIN)!=HAL_OK)return 0;
        HAL_RTCEx_BKUPWrite(rtc,RTC_BKP_DR0,0x4C503031U);
    }
    return HAL_RTCEx_EnableBypassShadow(rtc)==HAL_OK;
#else
    return 0;
#endif
}


int SensorTime_Init(RTC_HandleTypeDef *rtc,IWDG_HandleTypeDef *watchdog) {
    ready=0;timeRtc=rtc;lastMs=lastHalMs=HAL_GetTick();originMs=lastMs;
    sensorTimeDiagnostics[0]=0;lsiHz=LSI_VALUE;
    uint64_t start,end;
    if(!SensorTime_Snapshot(&start))return 0;
    /* Calibrate against the factory-trimmed HSI/SysTick while fully awake.
     * This is a scheduling reference, not a wall-clock/UTC measurement. */
    uint32_t began=HAL_GetTick();
    while((uint32_t)(HAL_GetTick()-began)<2000U) {
        HAL_IWDG_Refresh(watchdog);HAL_Delay(1);
    }
    uint32_t elapsed=HAL_GetTick()-began;
    if(!SensorTime_Snapshot(&end)||end<=start||!elapsed)return 0;
    uint64_t measured=(end-start)*(rtc->Init.AsynchPrediv+1U)*1000U/elapsed;
    if(measured<24000U||measured>60000U)return 0;
    lsiHz=(uint32_t)measured;originUnits=lastUnits=end;
    originMs=lastMs=lastHalMs=HAL_GetTick();ready=1;
    sensorTimeDiagnostics[0]=1;sensorTimeDiagnostics[1]=lsiHz;return 1;
}
uint32_t SensorTime_NowMs(void) {
    uint32_t halNow=HAL_GetTick();uint64_t current;
    if(ready && SensorTime_Snapshot(&current) && current>=lastUnits) {
        lastUnits=current;
        uint32_t now=originMs+(uint32_t)((current-originUnits)*(timeRtc->Init.AsynchPrediv+1U)*1000U/lsiHz);
        /* Rounding can repeat a millisecond, but never move time backward. */
        if((int32_t)(now-lastMs)>=0)lastMs=now;
    } else {
        if(ready){ready=0;sensorTimeDiagnostics[0]=0;++sensorTimeDiagnostics[2];}
        lastMs+=(uint32_t)(halNow-lastHalMs);
    }
    lastHalMs=halNow;sensorTimeDiagnostics[3]=lastMs;return lastMs;
}
uint32_t SensorTime_LsiHz(void) {return lsiHz;}
int SensorTime_RtcReady(void) {return ready && __HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY);}
int SensorTime_RtcUnits(uint64_t *units) {return units && ready && SensorTime_Snapshot(units);}
