#include "SensorPower.h"
#include "main.h"
#include <stdio.h>

extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1,hspi2;
extern UART_HandleTypeDef huart1;
static RTC_HandleTypeDef *wakeRtc;
static IWDG_HandleTypeDef *wakeWatchdog;
static volatile uint8_t radioEvent,rtcEvent;
#if BRASENS_SENSOR_LOWPOWER && BRASENS_SENSOR_DEBUG
static uint32_t reportDue;
#endif
volatile uint32_t powerDiagnostics[10]; /* state, stops, sleeps, RTC Hz, error,
    last actual ms, reason, max slice, GPIO wakes, RTC wakes */

void SensorPower_Init(RTC_HandleTypeDef *rtc,IWDG_HandleTypeDef *watchdog) {
    wakeRtc=rtc;wakeWatchdog=watchdog;
#if BRASENS_SENSOR_LOWPOWER
    /* Probe debug bits can survive a target reset. Keep SWD in RUN while
     * allowing real sleep/STOP even with the probe physically attached. */
    HAL_DBGMCU_DisableDBGSleepMode();
    HAL_DBGMCU_DisableDBGStopMode();
    HAL_DBGMCU_DisableDBGStandbyMode();
    HAL_PWREx_EnableUltraLowPower();
    /* Wait for the internal reference on wake instead of using it unstabilized. */
    HAL_PWREx_DisableFastWakeUp();
#endif
    __HAL_RCC_WAKEUPSTOP_CLK_CONFIG(RCC_STOP_WAKEUPCLOCK_HSI);
    powerDiagnostics[3]=SensorTime_LsiHz();
}
void SensorPower_RadioEvent(void){radioEvent=1;++powerDiagnostics[8];}
void SensorPower_RadioConsumed(void){radioEvent=0;}
void SensorPower_RtcEvent(void){rtcEvent=1;++powerDiagnostics[9];}

void SensorPower_WaitForInterrupt(void) {
    if(wakeWatchdog)HAL_IWDG_Refresh(wakeWatchdog);
#if BRASENS_SENSOR_LOWPOWER
    uint32_t mask=__get_PRIMASK();__disable_irq();
    if(!radioEvent){++powerDiagnostics[2];__DSB();HAL_PWR_EnterSLEEPMode(PWR_MAINREGULATOR_ON,PWR_SLEEPENTRY_WFI);}
    __set_PRIMASK(mask);
#else
    HAL_Delay(1);
#endif
}
static int SensorPower_BusesReady(void) {
    return HAL_I2C_GetState(&hi2c1)==HAL_I2C_STATE_READY &&
        HAL_SPI_GetState(&hspi1)==HAL_SPI_STATE_READY && HAL_SPI_GetState(&hspi2)==HAL_SPI_STATE_READY &&
        HAL_UART_GetState(&huart1)==HAL_UART_STATE_READY;
}
void SensorPower_IdleUntil(uint32_t deadline,SensorPowerReason reason) {
    powerDiagnostics[6]=(uint32_t)reason;
#if BRASENS_SENSOR_LOWPOWER
    if(__get_IPSR() || __get_PRIMASK())return;
    if(!wakeRtc || !wakeWatchdog){SensorPower_WaitForInterrupt();return;}
    while(SensorDeadline_Remaining(SensorTime_NowMs(),deadline)>0U) {
        HAL_IWDG_Refresh(wakeWatchdog);
#if BRASENS_SENSOR_DEBUG
        uint32_t reportNow=SensorTime_NowMs();
        if(!SensorDeadline_Remaining(reportNow,reportDue)) {
            reportDue=reportNow+10000U;char message[128];
            int count=snprintf(message,sizeof(message),"[S] Power idle: stop=%lu sleep=%lu uptime=%lu last_ms=%lu error=%lu\r\n",
                (unsigned long)powerDiagnostics[1],(unsigned long)powerDiagnostics[2],
                (unsigned long)reportNow,(unsigned long)powerDiagnostics[5],(unsigned long)powerDiagnostics[4]);
            if(count>0 && (size_t)count<sizeof(message))HAL_UART_Transmit(&huart1,(uint8_t *)message,(uint16_t)count,100);
            HAL_IWDG_Refresh(wakeWatchdog);
        }
#endif
        uint32_t remaining=SensorDeadline_Remaining(SensorTime_NowMs(),deadline);
        if(!remaining)return;
        uint32_t slice=SensorPower_StopBudget(wakeWatchdog->Init.Prescaler,wakeWatchdog->Init.Reload);
        if(slice>BRASENS_SENSOR_STOP_MAX_MS)slice=BRASENS_SENSOR_STOP_MAX_MS;
        if(slice>remaining)slice=remaining;
        if(slice<SENSOR_STOP_MIN_MS || !SensorTime_RtcReady() || !SensorPower_BusesReady()) {
            SensorPower_WaitForInterrupt();return;
        }
        if(radioEvent)return;
        uint16_t counter;
        if(!SensorPower_WakeCounter(slice,SensorTime_LsiHz(),&counter)){powerDiagnostics[4]=1;return;}
        /* HAL calls with timeouts run while SysTick is still available. */
        if(HAL_RTCEx_DeactivateWakeUpTimer(wakeRtc)!=HAL_OK){powerDiagnostics[4]=2;return;}
        rtcEvent=0;
        if(HAL_RTCEx_SetWakeUpTimer_IT(wakeRtc,counter,RTC_WAKEUPCLOCK_RTCCLK_DIV16)!=HAL_OK) {
            powerDiagnostics[4]=3;return;
        }
        HAL_IWDG_Refresh(wakeWatchdog);
        uint32_t before=SensorTime_NowMs(),mask=__get_PRIMASK();__disable_irq();
        /* A latched IRQ or elapsed deadline between arming and WFI aborts STOP. */
        if(radioEvent || rtcEvent || NVIC_GetPendingIRQ(RTC_IRQn) || NVIC_GetPendingIRQ(EXTI0_1_IRQn) ||
           (SCB->ICSR&SCB_ICSR_PENDSTSET_Msk) ||
           !SensorDeadline_Remaining(before,deadline)) {
            __set_PRIMASK(mask);HAL_RTCEx_DeactivateWakeUpTimer(wakeRtc);return;
        }
        uint32_t apb1=RCC->APB1ENR,apb2=RCC->APB2ENR;
        const uint32_t off1=RCC_APB1ENR_I2C1EN|RCC_APB1ENR_SPI2EN|RCC_APB1ENR_TIM2EN;
        const uint32_t off2=RCC_APB2ENR_SPI1EN|RCC_APB2ENR_USART1EN;
        /* Register and GPIO configurations are retained; no HAL deinit or reset. */
        RCC->APB1ENR&=~off1;RCC->APB2ENR&=~off2;
        HAL_SuspendTick();powerDiagnostics[0]=2;
        if(slice>powerDiagnostics[7])powerDiagnostics[7]=slice;
        __DSB();HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON,PWR_STOPENTRY_WFI);
        HAL_IWDG_Refresh(wakeWatchdog);
        /* STOPWUCK selects the same 16 MHz HSI as the run configuration. */
        RCC->APB1ENR=(RCC->APB1ENR&~off1)|(apb1&off1);
        RCC->APB2ENR=(RCC->APB2ENR&~off2)|(apb2&off2);
        /* STOP retains SysTick LOAD/VAL and all prescalers. HSI is both RUN
         * and wake clock, so reinitializing the same 1 kHz timer wastes every
         * wake-up. Verify the actual source before retaining that timebase. */
        if(SystemCoreClock!=16000000U ||
           __HAL_RCC_GET_SYSCLK_SOURCE()!=RCC_SYSCLKSOURCE_STATUS_HSI ||
           !__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY)) {
            powerDiagnostics[4]=4;powerDiagnostics[0]=3;
            HAL_ResumeTick();__set_PRIMASK(mask);
            /* Reboot reloads the durable journal; do not sample on a bad clock. */
            Error_Handler();return;
        }
        HAL_ResumeTick();__set_PRIMASK(mask);
        HAL_IWDG_Refresh(wakeWatchdog);powerDiagnostics[0]=0;++powerDiagnostics[1];
        uint32_t elapsed=SensorTime_NowMs()-before;powerDiagnostics[5]=elapsed;
        if(HAL_RTCEx_DeactivateWakeUpTimer(wakeRtc)!=HAL_OK){powerDiagnostics[4]=5;return;}
        if(!SensorTime_RtcReady()){powerDiagnostics[4]=6;return;}
        /* An external IRQ can wake before one RTC subsecond quantum elapsed.
         * Zero rounded milliseconds is an early wake, not a failed RTC. */
        if(!elapsed)return;
        if(radioEvent)return;
    }
#else
    (void)deadline;
#endif
}
void Enter_Sleep_Mode(uint16_t seconds) {
    SensorPower_IdleUntil(SensorTime_NowMs()+(uint32_t)seconds*1000U,SENSOR_POWER_IDLE);
}
