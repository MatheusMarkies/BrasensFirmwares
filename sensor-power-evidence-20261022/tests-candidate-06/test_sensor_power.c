#include "SensorPower.h"
#include "SensorCaptureSchedule.h"
#include "main.h"
#include <string.h>
#include <limits.h>

I2C_HandleTypeDef hi2c1;
SPI_HandleTypeDef hspi1,hspi2;
UART_HandleTypeDef huart1;
uint32_t SystemCoreClock=16000000;
static RTC_HandleTypeDef testRtc;
static IWDG_HandleTypeDef testWatchdog;
static uint32_t halTick,msTotal,armedCounter,stops,sleeps,feeds,deactivations;
static uint32_t scenario,clockBad,tickBad,errors,stopIrqMask,stopClocksOff;
static uint32_t debugDisableCalls,ulpCalls,initTickCalls,clockUpdateCalls;
static uint32_t setupFailure,backupMagic,timeWrites,dateWrites,backupAccess;
volatile uint32_t test_count,failure_line,finished,diagnostics[8];
#define CHECK(condition) do { if(!(condition)){failure_line=__LINE__;return;} } while(0)

static uint32_t bcd(uint32_t v){return (v/10U)*16U+v%10U;}
static void updateRtc(void){
    uint32_t units=(uint32_t)(((uint64_t)msTotal*37000U)/128000U);
    uint32_t sec=units/289U;
    RTC->TR=bcd(sec%60U)|(bcd((sec/60U)%60U)<<8)|(bcd((sec/3600U)%24U)<<16);
    RTC->DR=0x00260101U;RTC->SSR=288U-units%289U;
}
uint32_t HAL_GetTick(void){return halTick;}
void HAL_PWREx_EnableUltraLowPower(void){ulpCalls|=1U;PWR->CR|=PWR_CR_ULP;}
void HAL_PWREx_DisableFastWakeUp(void){ulpCalls|=2U;PWR->CR&=~PWR_CR_FWU;}
void HAL_DBGMCU_DisableDBGSleepMode(void){debugDisableCalls|=1U;DBGMCU->CR&=~DBGMCU_CR_DBG_SLEEP;}
void HAL_DBGMCU_DisableDBGStopMode(void){debugDisableCalls|=2U;DBGMCU->CR&=~DBGMCU_CR_DBG_STOP;}
void HAL_DBGMCU_DisableDBGStandbyMode(void){debugDisableCalls|=4U;DBGMCU->CR&=~DBGMCU_CR_DBG_STANDBY;}
void HAL_PWR_EnableBkUpAccess(void){++backupAccess;}
HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef *clock){
    if(clock->PeriphClockSelection!=RCC_PERIPHCLK_RTC || clock->RTCClockSelection!=RCC_RTCCLKSOURCE_LSI)return HAL_ERROR;
    return setupFailure==1?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_RTC_Init(RTC_HandleTypeDef *rtc){
    if(rtc->Instance!=RTC || rtc->Init.HourFormat!=RTC_HOURFORMAT_24 ||
       rtc->Init.AsynchPrediv!=127U || rtc->Init.SynchPrediv!=(LSI_VALUE/128U)-1U)return HAL_ERROR;
    return setupFailure==2?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_RTC_SetTime(RTC_HandleTypeDef *rtc,RTC_TimeTypeDef *time,uint32_t format){
    (void)rtc;++timeWrites;
    if(format!=RTC_FORMAT_BIN || time->Hours || time->Minutes || time->Seconds)return HAL_ERROR;
    return setupFailure==3?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_RTC_SetDate(RTC_HandleTypeDef *rtc,RTC_DateTypeDef *date,uint32_t format){
    (void)rtc;++dateWrites;
    if(format!=RTC_FORMAT_BIN || date->Year || date->Month!=RTC_MONTH_JANUARY ||
       date->Date!=1U || date->WeekDay!=RTC_WEEKDAY_SATURDAY)return HAL_ERROR;
    return setupFailure==4?HAL_ERROR:HAL_OK;
}
uint32_t HAL_RTCEx_BKUPRead(RTC_HandleTypeDef *rtc,uint32_t reg){(void)rtc;(void)reg;return backupMagic;}
void HAL_RTCEx_BKUPWrite(RTC_HandleTypeDef *rtc,uint32_t reg,uint32_t value){(void)rtc;(void)reg;backupMagic=value;}
HAL_StatusTypeDef HAL_RTCEx_EnableBypassShadow(RTC_HandleTypeDef *rtc){(void)rtc;return setupFailure==5?HAL_ERROR:HAL_OK;}
void HAL_Delay(uint32_t delay){halTick+=delay;msTotal+=delay;updateRtc();}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *h){(void)h;++feeds;return HAL_OK;}
HAL_I2C_StateTypeDef HAL_I2C_GetState(const I2C_HandleTypeDef *h){return h->State;}
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *h){return h->State;}
HAL_UART_StateTypeDef HAL_UART_GetState(const UART_HandleTypeDef *h){return h->gState;}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h,const uint8_t *p,uint16_t n,uint32_t timeout){
    (void)h;(void)p;(void)n;(void)timeout;return HAL_OK;
}
HAL_StatusTypeDef HAL_RTCEx_DeactivateWakeUpTimer(RTC_HandleTypeDef *h){
    (void)h;++deactivations;
    return (scenario==1 || (scenario==8 && stops))?HAL_ERROR:HAL_OK;
}
HAL_StatusTypeDef HAL_RTCEx_SetWakeUpTimer_IT(RTC_HandleTypeDef *h,uint32_t c,uint32_t clk){
    (void)h;(void)clk;armedCounter=c;
    if(scenario==2)return HAL_ERROR;
    if(scenario==3)SensorPower_RadioEvent();
    if(scenario==4)NVIC_SetPendingIRQ(RTC_IRQn);
    if(scenario==5)SensorPower_RtcEvent();
    if(scenario==6)SCB->ICSR|=SCB_ICSR_PENDSTSET_Msk;
    return HAL_OK;
}
void HAL_SuspendTick(void){}
void HAL_ResumeTick(void){}
HAL_StatusTypeDef HAL_InitTick(uint32_t priority){(void)priority;++initTickCalls;return tickBad?HAL_ERROR:HAL_OK;}
void SystemCoreClockUpdate(void){++clockUpdateCalls;SystemCoreClock=clockBad?2000000U:16000000U;}
void Error_Handler(void){++errors;}
void HAL_PWR_EnterSLEEPMode(uint32_t regulator,uint8_t entry){(void)regulator;(void)entry;++sleeps;HAL_Delay(1);}
void HAL_PWR_EnterSTOPMode(uint32_t regulator,uint8_t entry){
    (void)regulator;(void)entry;++stops;stopIrqMask=__get_PRIMASK();
    stopClocksOff=!(RCC->APB1ENR&(RCC_APB1ENR_I2C1EN|RCC_APB1ENR_SPI2EN|RCC_APB1ENR_TIM2EN)) &&
                  !(RCC->APB2ENR&(RCC_APB2ENR_SPI1EN|RCC_APB2ENR_USART1EN));
    uint32_t elapsed=(uint32_t)(((uint64_t)(armedCounter+1U)*16000U)/37000U);
    if(scenario==7)elapsed=12;
    if(scenario==9)elapsed=0;
    msTotal+=elapsed;updateRtc();SensorPower_RtcEvent();
    if(clockBad==1)SystemCoreClock=2000000U;
    if(clockBad==2)RCC->CFGR=RCC_SYSCLKSOURCE_STATUS_MSI;
    if(clockBad==3)RCC->CR&=~RCC_CR_HSIRDY;
    if(scenario==7)SensorPower_RadioEvent();
    if(scenario==10)RCC->CSR=0;
    if(scenario==11)RTC->TR=0;
}
static void resetTest(void){
    memset((void *)powerDiagnostics,0,sizeof(powerDiagnostics));
    memset((void *)sensorTimeDiagnostics,0,sizeof(sensorTimeDiagnostics));
    halTick=msTotal=1000;stops=sleeps=feeds=deactivations=0;
    scenario=clockBad=tickBad=errors=stopIrqMask=stopClocksOff=0;
    debugDisableCalls=ulpCalls=initTickCalls=clockUpdateCalls=0;DBGMCU->CR=0xA5A50007U;
    PWR->CR=PWR_CR_FWU|PWR_CR_DBP;RCC->CR=RCC_CR_HSIRDY;RCC->CFGR=RCC_SYSCLKSOURCE_STATUS_HSI;
    SysTick->LOAD=15999U;SysTick->VAL=1234U;
    SystemCoreClock=16000000U;__set_PRIMASK(0);
    SCB->ICSR=0;NVIC->ISPR[0]=0;RCC->CSR=RCC_CSR_LSIRDY;
    RCC->APB1ENR=RCC_APB1ENR_I2C1EN|RCC_APB1ENR_SPI2EN|RCC_APB1ENR_TIM2EN|RCC_APB1ENR_PWREN;
    RCC->APB2ENR=RCC_APB2ENR_SPI1EN|RCC_APB2ENR_USART1EN|RCC_APB2ENR_SYSCFGEN;
    hi2c1.State=HAL_I2C_STATE_READY;hspi1.State=hspi2.State=HAL_SPI_STATE_READY;huart1.gState=HAL_UART_STATE_READY;
    testRtc.Instance=RTC;testRtc.Init.AsynchPrediv=127;testRtc.Init.SynchPrediv=288;
    testWatchdog.Init.Prescaler=IWDG_PRESCALER_4;testWatchdog.Init.Reload=4095;
    SensorPower_RadioConsumed();updateRtc();
    SensorTime_Init(&testRtc,&testWatchdog);SensorPower_Init(&testRtc,&testWatchdog);
}
void run_tests(void){
    resetTest();CHECK(debugDisableCalls==7U);CHECK(DBGMCU->CR==0xA5A50000U);++test_count;
    CHECK(ulpCalls==3U);CHECK((PWR->CR&(PWR_CR_ULP|PWR_CR_FWU|PWR_CR_DBP))==(PWR_CR_ULP|PWR_CR_DBP));++test_count;
    uint16_t counter;uint64_t units,next;
    SensorCaptureSchedule capture={.first=1};
    CHECK(SensorCaptureSchedule_Ready(&capture,1000U));
    SensorCaptureSchedule_WakeResult(&capture,1000U,1050U,0);
    CHECK(capture.first && capture.lastStartedMs==0U);
    CHECK(!SensorCaptureSchedule_Ready(&capture,6000U));
    CHECK(SensorCaptureSchedule_Ready(&capture,6050U));
    SensorCaptureSchedule_WakeResult(&capture,6050U,7350U,1);
    CHECK(!capture.first&&!capture.wakeRetryPending);
    CHECK(capture.lastStartedMs==6050U);
    CHECK(!SensorCaptureSchedule_Ready(&capture,906049U));
    CHECK(SensorCaptureSchedule_Ready(&capture,906050U));++test_count;

    capture.lastStartedMs=UINT32_MAX-900010U;
    CHECK(!SensorCaptureSchedule_Ready(&capture,UINT32_MAX-11U));
    CHECK(SensorCaptureSchedule_Ready(&capture,UINT32_MAX-10U));
    SensorCaptureSchedule_WakeResult(&capture,UINT32_MAX-10U,UINT32_MAX-5U,0);
    CHECK(!capture.first&&capture.lastStartedMs==UINT32_MAX-900010U);
    CHECK(!SensorCaptureSchedule_Ready(&capture,4993U));
    CHECK(SensorCaptureSchedule_Ready(&capture,4994U));
    SensorCaptureSchedule_WakeResult(&capture,4994U,5000U,1);
    CHECK(SensorCaptureSchedule_Deadline(&capture,5000U)==904994U);++test_count;

    testRtc.Instance=RTC;
    CHECK(SensorTime_InitRtc(&testRtc));CHECK(backupAccess==1U);
    CHECK(timeWrites==1U&&dateWrites==1U&&backupMagic==0x4C503031U);++test_count;
    CHECK(SensorTime_InitRtc(&testRtc));
    CHECK(timeWrites==1U&&dateWrites==1U);++test_count;
    for(setupFailure=1;setupFailure<=5;++setupFailure){
        backupMagic=0;CHECK(!SensorTime_InitRtc(&testRtc));
    }
    CHECK(!SensorTime_InitRtc(NULL));setupFailure=0;++test_count;

    CHECK(SensorDeadline_Remaining(UINT32_MAX-10U,20U)==31U);
    CHECK(SensorDeadline_Remaining(20U,UINT32_MAX-10U)==0U);
    CHECK(SensorDeadline_Earlier(UINT32_MAX-10U,20U,5U)==5U);
    CHECK(SensorPower_StopBudget(0,4095)==136U);
    CHECK(!SensorPower_StopBudget(7,4095));CHECK(!SensorPower_StopBudget(0,4096));
    CHECK(SensorPower_WakeCounter(100,37000,&counter)&&counter==230U);
    CHECK(!SensorPower_WakeCounter(UINT32_MAX,60000,&counter));
    CHECK(!SensorPower_WakeCounter(0,37000,&counter));
    CHECK(!SensorPower_WakeCounter(10,23999,&counter));++test_count;

    CHECK(SensorTime_DecodeRtc(0x235959,0x000229,0,289,&units));
    CHECK(SensorTime_DecodeRtc(0,0x000301,288,289,&next)&&next==units+1U);
    CHECK(!SensorTime_DecodeRtc(0,0x010229,288,289,&next));
    CHECK(!SensorTime_DecodeRtc(0x00005A,0x000101,288,289,&next));
    CHECK(!SensorTime_DecodeRtc(0x240000,0x000101,288,289,&next));
    CHECK(!SensorTime_DecodeRtc(0,0x000101,289,289,&next));++test_count;

    resetTest();CHECK(SensorTime_RtcReady());CHECK(SensorTime_LsiHz()>=36900U&&SensorTime_LsiHz()<=37100U);
    uint32_t before=SensorTime_NowMs(),halBefore=halTick;
    msTotal+=1000;updateRtc();uint32_t after=SensorTime_NowMs();
    CHECK(after-before>=996U&&after-before<=1004U);CHECK(halTick==halBefore);++test_count;

    RCC->CSR=0;CHECK(!SensorTime_RtcReady());before=SensorTime_NowMs();HAL_Delay(17);
    CHECK(SensorTime_NowMs()==before+17U);CHECK(sensorTimeDiagnostics[2]==1);++test_count;

    resetTest();before=SensorTime_NowMs();RTC->TR=0;
    CHECK(SensorTime_NowMs()==before);CHECK(!SensorTime_RtcReady());HAL_Delay(9);
    CHECK(SensorTime_NowMs()==before+9U);++test_count;

    resetTest();before=SensorTime_NowMs();uint32_t apb1=RCC->APB1ENR,apb2=RCC->APB2ENR;
    /* Foreground re-enters idle after a sub-5 ms shallow wait. */
    for(unsigned retry=0;retry<20U && SensorDeadline_Remaining(SensorTime_NowMs(),before+350U);++retry)
        SensorPower_IdleUntil(before+350U,SENSOR_POWER_IDLE);
    CHECK(stops>=3 && stops<=5);CHECK(powerDiagnostics[1]==stops);CHECK(!errors);
    CHECK(SensorTime_NowMs()-before>=350U&&SensorTime_NowMs()-before<=354U);
    CHECK(stopIrqMask==1 && stopClocksOff);CHECK(!__get_PRIMASK());
    CHECK(RCC->APB1ENR==apb1 && RCC->APB2ENR==apb2);CHECK(powerDiagnostics[7]==130U);CHECK(powerDiagnostics[7]<=SensorPower_StopBudget(0,4095));++test_count;
    CHECK(!initTickCalls&&!clockUpdateCalls);CHECK(SysTick->LOAD==15999U&&SysTick->VAL==1234U);++test_count;

    resetTest();hi2c1.State=HAL_I2C_STATE_BUSY;SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);
    CHECK(!stops&&sleeps==1);hi2c1.State=HAL_I2C_STATE_READY;RCC->CSR=0;
    SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);CHECK(!stops&&sleeps==2);++test_count;
    SensorPower_Init(NULL,&testWatchdog);
    SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);CHECK(!stops&&sleeps==3);

    for(uint32_t which=1;which<=2;++which){resetTest();scenario=which;
        SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_RETRY);
        CHECK(!stops);CHECK(powerDiagnostics[4]==which+1U);CHECK(!__get_PRIMASK());}++test_count;

    for(uint32_t which=3;which<=6;++which){resetTest();scenario=which;
        SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_RETRY);
        CHECK(!stops);CHECK(!__get_PRIMASK());CHECK(deactivations==2);}++test_count;

    resetTest();scenario=7;before=SensorTime_NowMs();
    SensorPower_IdleUntil(before+100,SENSOR_POWER_IDLE);
    CHECK(stops==1);CHECK(SensorTime_NowMs()-before<=16U);CHECK(SensorTime_NowMs()-before>=8U);
    CHECK(powerDiagnostics[8]==1);CHECK(!__get_PRIMASK());++test_count;

    resetTest();SensorPower_RadioEvent();SensorPower_WaitForInterrupt();CHECK(!sleeps&&!stops);
    SensorPower_RadioConsumed();SensorPower_WaitForInterrupt();CHECK(sleeps==1);
    __set_PRIMASK(1);SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);CHECK(!stops);__set_PRIMASK(0);++test_count;

    for(uint32_t which=1;which<=3;++which){resetTest();clockBad=which;
        SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);
        CHECK(stops==1&&errors==1);CHECK(powerDiagnostics[4]==4);CHECK(!__get_PRIMASK());}++test_count;

    resetTest();scenario=8;SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);
    CHECK(stops==1&&powerDiagnostics[4]==5);CHECK(!__get_PRIMASK());++test_count;

    resetTest();scenario=9;SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);
    CHECK(stops==1&&powerDiagnostics[4]==0);CHECK(!__get_PRIMASK());
    CHECK(SensorTime_RtcReady());CHECK(!errors);
    CHECK(RCC->APB1ENR&(RCC_APB1ENR_I2C1EN|RCC_APB1ENR_TIM2EN));
    scenario=0;SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);
    CHECK(stops>1&&powerDiagnostics[4]==0);++test_count;
    for(uint32_t which=10;which<=11;++which){resetTest();scenario=which;
        SensorPower_IdleUntil(SensorTime_NowMs()+100,SENSOR_POWER_IDLE);
        CHECK(stops==1&&powerDiagnostics[4]==6);CHECK(!__get_PRIMASK());
        CHECK(!SensorTime_RtcReady());CHECK(!errors);}
    ++test_count;

    resetTest();before=SensorTime_NowMs();SensorPower_IdleUntil(before,SENSOR_POWER_IDLE);CHECK(!stops&&!sleeps);
    SensorPower_IdleUntil(before+3,SENSOR_POWER_IDLE);CHECK(!stops&&sleeps==1);++test_count;

    diagnostics[0]=stops;diagnostics[1]=sleeps;diagnostics[2]=feeds;finished=1;
}
