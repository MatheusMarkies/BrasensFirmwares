#include "LORA.h"
#include "SensorPower.h"

SPI_HandleTypeDef hspi1;
IWDG_HandleTypeDef hiwdg;
volatile int fixture_final_mode;
uint8_t fixture_payload[7]={0x00,0x11,0x22,0x7F,0x80,0xFE,0xFF};

int fixture_run(uint32_t mode,uint32_t timeout) {
    LoRa radio={0};
    radio.CS_port=GPIOA;radio.CS_pin=GPIO_PIN_4;radio.hSPIx=&hspi1;
    radio.current_mode=(int)mode;
    int result=LoRa_transmit(&radio,fixture_payload,sizeof(fixture_payload),(uint16_t)timeout);
    fixture_final_mode=radio.current_mode;
    return result;
}

uint32_t HAL_GetTick(void){return 0;}
void HAL_Delay(uint32_t delay){(void)delay;}
void SensorPower_WaitForInterrupt(void){}
HAL_StatusTypeDef HAL_IWDG_Refresh(IWDG_HandleTypeDef *watchdog){(void)watchdog;return HAL_OK;}
void HAL_GPIO_WritePin(GPIO_TypeDef *port,uint16_t pin,GPIO_PinState state){(void)port;(void)pin;(void)state;}
HAL_SPI_StateTypeDef HAL_SPI_GetState(SPI_HandleTypeDef *spi){(void)spi;return HAL_SPI_STATE_READY;}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi,uint8_t *data,uint16_t count,uint32_t timeout){
    (void)spi;(void)data;(void)count;(void)timeout;return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *spi,uint8_t *data,uint16_t count,uint32_t timeout){
    (void)spi;(void)data;(void)count;(void)timeout;return HAL_OK;
}
