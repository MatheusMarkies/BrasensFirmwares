/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2026 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>

#include "st25dv_driver.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define ADS1115_ADDR  (0x48 << 1)
#define ADS_REG_CONV  0x00
#define ADS_REG_CONF  0x01

//#define TORQ_DEBUG
#define CHARGE_SECONDS 20U
#define RF_WINDOW_SECONDS 1U  /* O leitor consulta a cada 500 ms. */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
#ifdef TORQ_DEBUG
#define DEBUG_PRINT(...) printf(__VA_ARGS__)
#else
  #define DEBUG_PRINT(...) do {} while(0)
#endif

#define LPD_HIGH()   HAL_GPIO_WritePin(LPD_GPIO_Port, LPD_Pin, GPIO_PIN_SET)
#define LPD_LOW()  HAL_GPIO_WritePin(LPD_GPIO_Port, LPD_Pin, GPIO_PIN_RESET)
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

RTC_HandleTypeDef hrtc;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
typedef enum {
	CONFIG_NFC = 0,
	CHARGING = 2,
	TARING = 3,
	READING = 4,
	WRITE_MAILBOX = 5,
	SENDING = 6,
} Process_State;

uint8_t is_NFC_configured = 0;
uint8_t is_tared = 0;
uint8_t is_readed = 0;

volatile Process_State state = CHARGING;
volatile uint8_t conversion_ready = 0;
/* Inspeção por SWD, sem manter a UART ligada. */
volatile uint8_t last_mb_ctrl;
volatile uint32_t mb_written, mb_collected, mb_pending, mb_failed;
volatile uint32_t adc_errors, nfc_errors;

int32_t raw_val;
int16_t taring_raw_val;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_RTC_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

volatile uint8_t i2c_state = 0;
bool I2C_PULLUP_ON(void) {
	HAL_GPIO_WritePin(ACT_I2C_GPIO_Port, ACT_I2C_Pin, GPIO_PIN_RESET);
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) {
		HAL_I2C_DeInit(&hi2c1);
		HAL_GPIO_WritePin(ACT_I2C_GPIO_Port, ACT_I2C_Pin, GPIO_PIN_SET);
		return false;
	}
	i2c_state = 1;
	return true;
}
void I2C_PULLUP_OFF(void) {
	HAL_I2C_DeInit(&hi2c1);
	HAL_GPIO_WritePin(ACT_I2C_GPIO_Port, ACT_I2C_Pin, GPIO_PIN_SET);
	i2c_state = 0;
}

volatile uint8_t measurement_state = 0;
void MEASUREMENT_ON(void) {
	HAL_GPIO_WritePin(ACT_MEAS_GPIO_Port, ACT_MEAS_Pin, GPIO_PIN_RESET);
	measurement_state = 1;
}
void MEASUREMENT_OFF(void) {
	HAL_GPIO_WritePin(ACT_MEAS_GPIO_Port, ACT_MEAS_Pin, GPIO_PIN_SET);
	measurement_state = 0;
}

static void Enter_Sleep_Mode(uint16_t seconds) {
#ifdef TORQ_DEBUG
	HAL_UART_DeInit(&huart1);
#endif
	/* LSI / 16, até 28 s com o LSI nominal de 37 kHz. */
	uint32_t ticks = ((uint32_t)seconds * LSI_VALUE) / 16U;
	__HAL_RTC_WAKEUPTIMER_EXTI_CLEAR_FLAG();
	HAL_NVIC_ClearPendingIRQ(RTC_IRQn);
	if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, ticks - 1U,
			RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK) {
		Error_Handler();
	}
	HAL_SuspendTick();
	HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);
	HAL_ResumeTick();
	SystemClock_Config();
	HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
#ifdef TORQ_DEBUG
	HAL_UART_Init(&huart1);
#endif
}

static void ALERT_Enable_IT(void) {
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    GPIO_InitStruct.Pin = ALERT_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(ALERT_GPIO_Port, &GPIO_InitStruct);

    __HAL_GPIO_EXTI_CLEAR_IT(ALERT_Pin);
    HAL_NVIC_ClearPendingIRQ(ALERT_EXTI_IRQn);
    HAL_NVIC_EnableIRQ(ALERT_EXTI_IRQn);
}

static void ALERT_Disable_Analog(void) {
    HAL_NVIC_DisableIRQ(ALERT_EXTI_IRQn);
    /* No STM32L0, HAL_GPIO_DeInit desconecta o EXTI e volta o pino para GPIO_MODE_ANALOG */
    HAL_GPIO_DeInit(ALERT_GPIO_Port, ALERT_Pin);
    __HAL_GPIO_EXTI_CLEAR_IT(ALERT_Pin);
    HAL_NVIC_ClearPendingIRQ(ALERT_EXTI_IRQn);
}

int ADS1115_Start_SingleShot(void) {
    uint8_t init_hi_thresh[3] = { 0x03, 0x80, 0x00 };
    uint8_t init_lo_thresh[3] = { 0x02, 0x00, 0x00 };

    if (HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, init_hi_thresh, 3, 100) != HAL_OK) return -1;
    if (HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, init_lo_thresh, 3, 100) != HAL_OK) return -1;

    uint8_t config[3];
    config[0] = ADS_REG_CONF;
    config[1] = 0xC5;
    config[2] = 0x80; // ALERT/RDY ativo em nível baixo

    conversion_ready = 0;
    /* Q2 (2V_I2C / R18) já está ligado aqui: ativa a interrupção no PA12 só agora */
    ALERT_Enable_IT();

    if (HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, config, 3, 100) != HAL_OK) return -1;

    return 1;
}

static bool read_adc(int16_t *sample) {
    bool ok = false;
    uint8_t buf[2];
    MEASUREMENT_ON();
    HAL_Delay(4);
    if (!I2C_PULLUP_ON() || ADS1115_Start_SingleShot() < 0)
        goto cleanup;

    uint32_t start = HAL_GetTick();
    while (!conversion_ready && (HAL_GetTick() - start) < 15U) {
        __WFI(); /* Adormece a CPU até o pulso do ALERT ou o próximo tick de 1 ms */
    }

    if (HAL_I2C_Mem_Read(&hi2c1, ADS1115_ADDR, ADS_REG_CONF,
            I2C_MEMADD_SIZE_8BIT, buf, 2, 10) != HAL_OK || !(buf[0] & 0x80U))
        goto cleanup;
    if (HAL_I2C_Mem_Read(&hi2c1, ADS1115_ADDR, ADS_REG_CONV,
            I2C_MEMADD_SIZE_8BIT, buf, 2, 10) != HAL_OK)
        goto cleanup;
    *sample = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
    ok = true;

cleanup:
    /* Volta PA12 para Analógico ANTES de desligar Q2 (2V_I2C) */
    ALERT_Disable_Analog();
    if (i2c_state) I2C_PULLUP_OFF();
    MEASUREMENT_OFF();
    if (!ok) adc_errors++;
    return ok;
}

int32_t NFC_I2C_WRITE(uint8_t addr, uint16_t reg, uint8_t *data, uint16_t len) {
	uint16_t dev_addr = (addr < 0x80) ? (addr << 1) : addr;
	HAL_StatusTypeDef status;
	uint32_t start_tick = HAL_GetTick();

	// Loop de polling recomendado pela AN5624 para aguardar a liberação do RF
	do {
		status = HAL_I2C_Mem_Write(&hi2c1, dev_addr, reg, I2C_MEMADD_SIZE_16BIT,
				data, len, 10);
		if (status == HAL_OK)
			return 0;

		// Se receber um NACK (RF ocupado), aguarda 1ms e tenta de novo
		HAL_Delay(1);
	} while ((HAL_GetTick() - start_tick) < 20);

	return -1;
}

int32_t NFC_I2C_READ(uint8_t addr, uint16_t reg, uint8_t *data, uint16_t len) {
	uint16_t dev_addr = (addr < 0x80) ? (addr << 1) : addr;
	HAL_StatusTypeDef status;
	uint32_t start_tick = HAL_GetTick();

	do {
		status = HAL_I2C_Mem_Read(&hi2c1, dev_addr, reg, I2C_MEMADD_SIZE_16BIT,
				data, len, 10);
		if (status == HAL_OK)
			return 0;

		HAL_Delay(1);
	} while ((HAL_GetTick() - start_tick) < 20);

	return -1;
}

void platform_delay(uint32_t ms) {
	HAL_Delay(ms); // Independente da troca de range do MSI
}

st25dv_io_t st25_driver = { .i2c_write = NFC_I2C_WRITE,
		.i2c_read = NFC_I2C_READ, .delay_ms = platform_delay };

static bool nfc_open(void) {
	LPD_LOW();
	HAL_Delay(5);
	if (I2C_PULLUP_ON()) return true;
	LPD_HIGH();
	return false;
}

static void nfc_close(void) {
	I2C_PULLUP_OFF();
	LPD_HIGH();
}

static bool enable_harvesting(void) {
	if (!nfc_open()) return false;
	bool ok = ST25DV_EH_Enable_Dyn(&st25_driver) == 0;
	nfc_close();
	return ok;
}

static bool read_mb_ctrl(uint8_t *ctrl) {
	if (NFC_I2C_READ(ST25DV_ADDR_USER_DYN, ST25DV_REG_MB_CTRL_DYN,
			ctrl, 1) != 0) return false;
	last_mb_ctrl = *ctrl;
	return true;
}

/* A entrada em LPD pode reiniciar a parte dinâmica. Conferir antes de escrever. */
static bool mailbox_ready(uint8_t *ctrl) {
	if (!read_mb_ctrl(ctrl)) return false;
	if (*ctrl & ST25DV_MB_EN_MASK) return true;
	return ST25DV_MB_Enable_Dyn(&st25_driver) == 0 && read_mb_ctrl(ctrl)
			&& (*ctrl & ST25DV_MB_EN_MASK);
}

static bool NFC_Provision(void) {
	if (!nfc_open()) return false;
	bool ok = false;
	uint8_t eh, mb, wdg, ctrl;
	if (ST25DV_Init(&st25_driver) ||
			ST25DV_EH_ReadConfig_Static(&st25_driver, &eh) ||
			ST25DV_MB_ReadConfig_Static(&st25_driver, &mb) ||
			NFC_I2C_READ(ST25DV_ADDR_SYSCFG, ST25DV_REG_MB_WDG, &wdg, 1) ||
			!read_mb_ctrl(&ctrl)) goto close;

	/* Evita regravar EEPROM a cada partida. Escritas exigem FTM desativado. */
	if (!eh || !mb || (wdg & 7U)) {
		if (ctrl & (ST25DV_MB_HOST_PUT_MSG | ST25DV_MB_RF_PUT_MSG)) goto close;
		uint8_t zero = 0;
		if ((ctrl & ST25DV_MB_EN_MASK) &&
				NFC_I2C_WRITE(ST25DV_ADDR_USER_DYN, ST25DV_REG_MB_CTRL_DYN,
						&zero, 1)) goto close;
		if (ST25DV_I2C_PresentPassword(&st25_driver) ||
				!ST25DV_I2C_IsSessionOpen(&st25_driver)) goto close;
		if (!eh && ST25DV_EH_Enable_Static(&st25_driver)) goto close;
		if (!mb && ST25DV_MB_Enable_Static(&st25_driver)) goto close;
		if (wdg & 7U) {
			if (NFC_I2C_WRITE(ST25DV_ADDR_SYSCFG, ST25DV_REG_MB_WDG,
					&zero, 1)) goto close;
			HAL_Delay(10);
		}
		if (ST25DV_EH_ReadConfig_Static(&st25_driver, &eh) || !eh ||
				ST25DV_MB_ReadConfig_Static(&st25_driver, &mb) || !mb ||
				NFC_I2C_READ(ST25DV_ADDR_SYSCFG, ST25DV_REG_MB_WDG,
						&wdg, 1) || (wdg & 7U)) goto close;
	}
	ok = mailbox_ready(&ctrl);
close:
	nfc_close();
	return ok;
}

void LongToStr(int32_t num, char *str) {
	int i = 0;
	uint8_t isNegative = 0;

	if (num == 0) {
		str[0] = '0';
		str[1] = '\0';
		return;
	}

	if (num < 0) {
		isNegative = 1;
		num = -num;
	}

	while (num != 0) {
		str[i++] = (num % 10) + '0';
		num /= 10;
	}

	if (isNegative) {
		str[i++] = '-';
	}

	str[i] = '\0';

	for (int j = 0; j < i / 2; j++) {
		char temp = str[j];
		str[j] = str[i - 1 - j];
		str[i - 1 - j] = temp;
	}
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_USART1_UART_Init();
  MX_RTC_Init();
  /* USER CODE BEGIN 2 */
  HAL_PWREx_EnableUltraLowPower();
  HAL_PWREx_EnableFastWakeUp();
  HAL_DBGMCU_DisableDBGStopMode();

  HAL_NVIC_DisableIRQ(ALERT_EXTI_IRQn);
  MEASUREMENT_OFF();
  I2C_PULLUP_OFF();
  /* O CubeMX habilita o RTC com contador zero antes do primeiro STOP. */
  HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
#ifndef TORQ_DEBUG
  HAL_UART_DeInit(&huart1);
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
		switch (state) {
		case CHARGING:
			MEASUREMENT_OFF();
			if (!enable_harvesting()) {
				nfc_errors++;
				is_NFC_configured = 0;
			}
			Enter_Sleep_Mode(CHARGE_SECONDS);
			state = READING;
			break;

		case CONFIG_NFC:
			is_NFC_configured = NFC_Provision();
			if (!is_NFC_configured) nfc_errors++;
			state = CHARGING;
			break;

		case TARING:
			is_tared = read_adc(&taring_raw_val);
			state = CHARGING;
			break;

		case READING: {
			if (!is_NFC_configured) {
				state = CONFIG_NFC;
			} else if (!is_tared) {
				state = TARING;
			} else if (is_readed) {
				state = WRITE_MAILBOX;
			} else {
				int16_t sample;
				if (read_adc(&sample)) {
					raw_val = (int32_t)sample - taring_raw_val;
					is_readed = 1;
				}
				state = CHARGING;
			}
			break;
		}

		case WRITE_MAILBOX: {
			/* Manter o formato anterior de 12 bytes e a escala do protótipo. */
			char nfc_buffer[12] = {0};
			LongToStr(raw_val / 1000, nfc_buffer);
			uint8_t ctrl;
			state = CHARGING;
			if (!nfc_open()) {
				nfc_errors++;
				break;
			}
			if (!mailbox_ready(&ctrl)) {
				nfc_errors++;
				is_NFC_configured = 0;
				nfc_close();
				break;
			}
			if (ctrl & ST25DV_MB_RF_PUT_MSG) {
				/* Não sobrescrever uma mensagem enviada pelo leitor. */
				mb_pending++;
				nfc_close();
				break;
			}
			if (!(ctrl & ST25DV_MB_HOST_PUT_MSG)) {
				if (ST25DV_MB_WriteMessage(&st25_driver, (uint8_t *)nfc_buffer,
						sizeof(nfc_buffer)) != 0) {
					mb_failed++;
					nfc_close();
					break;
				}
				mb_written++;
				is_readed = 0;
			}
			/* Se a mensagem anterior ainda está pendente, reabrir a janela RF.
			   Manter LPD baixo durante o STOP para preservar a mailbox. */
			if (ST25DV_EH_Disable_Dyn(&st25_driver) != 0) nfc_errors++;
			I2C_PULLUP_OFF();
			state = SENDING;
			break;
		}

		case SENDING: {
			Enter_Sleep_Mode(RF_WINDOW_SECONDS);
			uint8_t ctrl;
			if (!I2C_PULLUP_ON() || !read_mb_ctrl(&ctrl)) {
				mb_failed++;
				nfc_errors++;
			} else if (!(ctrl & ST25DV_MB_EN_MASK) ||
					!(ctrl & ST25DV_MB_HOST_CURRENT_MSG) ||
					(ctrl & (ST25DV_MB_RF_MISS_MSG | ST25DV_MB_RF_PUT_MSG))) {
				mb_failed++;
			} else if (ctrl & ST25DV_MB_HOST_PUT_MSG) {
				mb_pending++;
			} else {
				mb_collected++;
				DEBUG_PRINT("Mailbox lida por RF\r\n");
			}
			/* CHARGING restaura EH também após falha ou mensagem pendente. */
			if (i2c_state) I2C_PULLUP_OFF();
			state = CHARGING;
			break;
		}
		default:
			state = CHARGING;
			break;
		}
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI
                              |RCC_OSCILLATORTYPE_MSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_5;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_MSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_I2C1
                              |RCC_PERIPHCLK_RTC;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_HSI;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_HSI;
  PeriphClkInit.RTCClockSelection = RCC_RTCCLKSOURCE_LSI;
  if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x00503D58;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief RTC Initialization Function
  * @param None
  * @retval None
  */
static void MX_RTC_Init(void)
{

  /* USER CODE BEGIN RTC_Init 0 */

  /* USER CODE END RTC_Init 0 */

  /* USER CODE BEGIN RTC_Init 1 */

  /* USER CODE END RTC_Init 1 */

  /** Initialize RTC Only
  */
  hrtc.Instance = RTC;
  hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  hrtc.Init.AsynchPrediv = 124;
  hrtc.Init.SynchPrediv = 295;
  hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  if (HAL_RTC_Init(&hrtc) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable the WakeUp
  */
  if (HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, 0, RTC_WAKEUPCLOCK_RTCCLK_DIV16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN RTC_Init 2 */

  /* USER CODE END RTC_Init 2 */

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, ACT_MEAS_Pin|ACT_I2C_Pin|LPD_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : PC13 PC14 PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA2 PA5
                           PA6 PA7 PA11 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_5
                          |GPIO_PIN_6|GPIO_PIN_7|GPIO_PIN_11|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ACT_MEAS_Pin ACT_I2C_Pin LPD_Pin */
  GPIO_InitStruct.Pin = ACT_MEAS_Pin|ACT_I2C_Pin|LPD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : PB0 PB1 PB2 PB10
                           PB11 PB12 PB13 PB14
                           PB15 PB3 PB4 PB5
                           PB8 PB9 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_2|GPIO_PIN_10
                          |GPIO_PIN_11|GPIO_PIN_12|GPIO_PIN_13|GPIO_PIN_14
                          |GPIO_PIN_15|GPIO_PIN_3|GPIO_PIN_4|GPIO_PIN_5
                          |GPIO_PIN_8|GPIO_PIN_9;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /*Configure GPIO pin : ALERT_Pin */
  GPIO_InitStruct.Pin = ALERT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(ALERT_GPIO_Port, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI4_15_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI4_15_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *hrtc) {
	__HAL_PWR_CLEAR_FLAG(PWR_FLAG_WU);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
	if (GPIO_Pin == ALERT_Pin) {
		conversion_ready = 1;
	}
}

int _write(int file, char *ptr, int len) {
	HAL_UART_Transmit(&huart1, (uint8_t*) ptr, len, 1000);
	return len;
}
/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
	/* User can add his own implementation to report the HAL error return state */
	__disable_irq();
	while (1) {
	}
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
