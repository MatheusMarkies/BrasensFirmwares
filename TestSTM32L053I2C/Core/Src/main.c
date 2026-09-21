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
#define DEBUG_STATEMACHINE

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
	CONFIG_ADC = 1,
	CHARGING = 2,
	TARING = 3,
	READING = 4,
	WRITE_MAILBOX = 5,
	SENDING = 6,
} Process_State;

uint8_t is_NFC_configured = 0;
uint8_t is_ADC_configured = 0;
uint8_t is_tared = 0;
uint8_t is_readed = 0;

volatile Process_State state = CHARGING;
volatile uint8_t conversion_ready = 0;
volatile uint8_t gpo_state = 0;

int16_t raw_val;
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
void I2C_PULLUP_ON(void) {
	HAL_GPIO_WritePin(ACT_GPIO_Port, ACT_Pin, GPIO_PIN_RESET);
	HAL_I2C_Init(&hi2c1);
	i2c_state = 1;
}
void I2C_PULLUP_OFF(void) {
	HAL_I2C_DeInit(&hi2c1);
	HAL_GPIO_WritePin(ACT_GPIO_Port, ACT_Pin, GPIO_PIN_SET);
	i2c_state = 0;
}

volatile uint8_t measurement_state = 0;
void MEASUREMENT_ON(void) {
	HAL_GPIO_WritePin(ACT_Test_GPIO_Port, ACT_Test_Pin, GPIO_PIN_RESET);
	measurement_state = 1;
}
void MEASUREMENT_OFF(void) {
	HAL_GPIO_WritePin(ACT_Test_GPIO_Port, ACT_Test_Pin, GPIO_PIN_SET);
	measurement_state = 0;
}

void Enter_Sleep_Mode(uint16_t tempo_segundos) {
	HAL_UART_DeInit(&huart1);
	HAL_I2C_DeInit(&hi2c1);
	HAL_SuspendTick();

	// 2. Configura o timer do RTC para acordar o sistema
	// O valor do counter depende do divisor de clock do RTC.
	// Ex: LSI a 32kHz / Div16 = 2000 ticks por segundo.
	uint32_t wakeup_ticks = tempo_segundos * 2000;
	HAL_RTCEx_SetWakeUpTimer_IT(&hrtc, wakeup_ticks,
	RTC_WAKEUPCLOCK_RTCCLK_DIV16);

	HAL_PWR_EnterSTOPMode(PWR_LOWPOWERREGULATOR_ON, PWR_STOPENTRY_WFI);

	SystemClock_Config();
	HAL_ResumeTick();

#ifdef TORQ_DEBUG
	HAL_UART_Init(&huart1);
#endif

	HAL_RTCEx_DeactivateWakeUpTimer(&hrtc);
}

int ADS1115_Start_SingleShot(void) {
    uint8_t init_hi_thresh[3] = { 0x03, 0x80, 0x00 };
    uint8_t init_lo_thresh[3] = { 0x02, 0x00, 0x00 };

    if (HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, init_hi_thresh, 3, 100) != HAL_OK) return -1;
    if (HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, init_lo_thresh, 3, 100) != HAL_OK) return -1;

    uint8_t config[3];
    config[0] = ADS_REG_CONF;

    config[1] = 0xC5;

    config[2] = 0x80;

    if (HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, config, 3, 100) != HAL_OK) return -1;

    return 1;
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
	} while ((HAL_GetTick() - start_tick) < 20); // Timeout máximo de 100ms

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

static void EH_Set(uint8_t on) {
	I2C_PULLUP_ON();
	LPD_LOW();
	HAL_Delay(5);

	uint8_t v = on ? 0x01 : 0x00;
	NFC_I2C_WRITE(0x53, 0x2002, &v, 1);

	I2C_PULLUP_OFF();
	LPD_HIGH();
}

static bool NFC_Provision(void) {
	I2C_PULLUP_ON();
	LPD_LOW();
	HAL_Delay(5);
	if (ST25DV_Init(&st25_driver) != 0)
		return false;
	else
		DEBUG_PRINT("ST25 Started! \r\n");

	if (ST25DV_I2C_PresentPassword(&st25_driver) != 0)
		return false;
	if (!ST25DV_I2C_IsSessionOpen(&st25_driver))
		return false;

	ST25DV_EH_Enable_Static(&st25_driver); /* EH_MODE = 0: colhe sozinho no campo */

	uint8_t gpo_cfg = 0xA0; /* GPO_EN | RF_GET_MSG_EN */
	NFC_I2C_WRITE(0x57, 0x0000, &gpo_cfg, 1);

	ST25DV_MB_Enable_Static(&st25_driver); /* MB_MODE = 1 */
	/* MB_WDG = 0 no registrador de sistema 0x000E: retenção infinita */

	uint8_t gpo_rd = 0;
	NFC_I2C_READ(0x57, 0x0000, &gpo_rd, 1);
	DEBUG_PRINT("GPO estatico=0x%02X (esperado 0xA0)\r\n", gpo_rd);

	uint8_t gpo_dyn_rd = 0;
	NFC_I2C_READ(0x53, 0x2000, &gpo_dyn_rd, 1);
	DEBUG_PRINT("GPO_Dyn=0x%02X (esperado 0xA0)\r\n", gpo_dyn_rd);

	uint8_t mb_wdg = 0x00; /* retencao infinita */
	NFC_I2C_WRITE(0x57, 0x000E, &mb_wdg, 1);

	int32_t mb_status = ST25DV_MB_Enable_Dyn(&st25_driver);

	if (mb_status != 0) {
	    DEBUG_PRINT("MB Enable Dyn FAIL: %ld\r\n", mb_status);
	    I2C_PULLUP_OFF();
	    LPD_HIGH();
	    return false;
	}

    I2C_PULLUP_OFF();
    LPD_HIGH();

	return true;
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
  MEASUREMENT_OFF();
  I2C_PULLUP_OFF();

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

			EH_Set(1);
			Enter_Sleep_Mode(20);
			state = READING;
			break;

		case CONFIG_NFC:
			NFC_Provision();
			EH_Set(1);

			HAL_Delay(5);
			is_NFC_configured = 1;
			state = CHARGING;
			break;

		case CONFIG_ADC:
			HAL_Delay(5);
			is_ADC_configured = 1;
			state = CHARGING;
			break;

		case TARING:
			DEBUG_PRINT("TARING... \r\n");

			if (!i2c_state)
				I2C_PULLUP_ON();

			if (!measurement_state) {
				MEASUREMENT_ON();
				HAL_Delay(4);
			}

			ADS1115_Start_SingleShot();

			uint32_t tickstart = HAL_GetTick();
			while (!conversion_ready && (HAL_GetTick() - tickstart < 15)) {

			}

			if (conversion_ready) {
				uint8_t reg = ADS_REG_CONV;
				uint8_t data[2];

				HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, &reg, 1, 100);
				HAL_I2C_Master_Receive(&hi2c1, ADS1115_ADDR, data, 2, 100);

				taring_raw_val = (data[0] << 8) | data[1];
				DEBUG_PRINT("ADC: %d\r\n", taring_raw_val);

				MEASUREMENT_OFF();
				I2C_PULLUP_OFF();

				is_tared = 1;
				conversion_ready = 0;

				state = CHARGING;
			} else {
#ifdef DEBUG_STATEMACHINE
				is_tared = 1;
#endif

				DEBUG_PRINT("TIMEOUT: Conversion TARING failed.\r\n");
				MEASUREMENT_OFF();
				I2C_PULLUP_OFF();

				state = CHARGING;
			}
			break;

		case READING:
			if (!is_NFC_configured) {
				state = CONFIG_NFC;
				break;
			}
			if (!is_ADC_configured) {
				state = CONFIG_ADC;
				break;
			}
			if (!is_tared) {
				state = TARING;
				break;
			}
			if (is_readed) {
				state = WRITE_MAILBOX;
				break;
			}

			DEBUG_PRINT("READING... \r\n");

			if (!i2c_state)
				I2C_PULLUP_ON();

			if (!measurement_state) {
				MEASUREMENT_ON();
				HAL_Delay(4);
			}

			ADS1115_Start_SingleShot();

			tickstart = HAL_GetTick();
			while (!conversion_ready && (HAL_GetTick() - tickstart < 30)) {
				// Aguarda a interrupção alterar a flag ou estourar 30 ms
			}

			if (conversion_ready) {
				uint8_t reg = ADS_REG_CONV;
				uint8_t data[2];

				HAL_I2C_Master_Transmit(&hi2c1, ADS1115_ADDR, &reg, 1, 100);
				HAL_I2C_Master_Receive(&hi2c1, ADS1115_ADDR, data, 2, 100);

				raw_val = (data[0] << 8) | data[1];
				raw_val -= taring_raw_val;
				DEBUG_PRINT("ADC: %d\r\n", raw_val);

				MEASUREMENT_OFF();
				I2C_PULLUP_OFF();

				is_readed = 1;
				conversion_ready = 0;

				state = CHARGING;
			} else {
#ifdef DEBUG_STATEMACHINE
				is_readed = 1;
#endif

				DEBUG_PRINT("TIMEOUT: Conversion failed.\r\n");
				MEASUREMENT_OFF();
				I2C_PULLUP_OFF();

				state = CHARGING;
			}
			break;

		case WRITE_MAILBOX:
			int32_t strain_uE = (raw_val * 1) / 1000;

			is_readed = 0;

			char nfc_buffer[12];
			memset(nfc_buffer, 0, sizeof(nfc_buffer));

			LongToStr(strain_uE, nfc_buffer);

			I2C_PULLUP_ON();
			LPD_LOW();
			HAL_Delay(5);

			uint8_t eh_ctrl = 0;
			NFC_I2C_READ(0x53, 0x2002, &eh_ctrl, 1);
			DEBUG_PRINT("[%lu ms] EH_CTRL_Dyn: 0x%02X (VCC_ON = %d)\r\n",
					HAL_GetTick(), eh_ctrl, (eh_ctrl & 0x08) ? 1 : 0);

			int32_t mb_err = ST25DV_MB_WriteMessage(&st25_driver,
					(uint8_t*) nfc_buffer, 12);

			I2C_PULLUP_OFF();

			if (mb_err != 0) {
				DEBUG_PRINT("[%lu ms]  MB write FAIL (Err: %d)\r\n",
						HAL_GetTick(), (int ) mb_err);
				state = CHARGING;

#ifdef DEBUG_STATEMACHINE
				state = SENDING;
#endif
			}

			state = SENDING;
			break;

		case SENDING:
			EH_Set(0);
			HAL_Delay(3);

			tickstart = HAL_GetTick();
			while (!gpo_state && (HAL_GetTick() - tickstart < 50)) {
				// Aguarda a interrupção alterar a flag ou estourar 30 ms
			}

			if (gpo_state) {
				DEBUG_PRINT("Sent successfully! \r\n");
			} else {
				DEBUG_PRINT("TIMEOUT: Sending failed.\r\n");
			}

			LPD_LOW();

			state = CHARGING;
			break;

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
  HAL_GPIO_WritePin(GPIOA, ACT_Test_Pin|ACT_Pin|ACT_I2C_Pin|LPD_Pin, GPIO_PIN_SET);

  /*Configure GPIO pins : PC13 PC14 PC15 */
  GPIO_InitStruct.Pin = GPIO_PIN_13|GPIO_PIN_14|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : PA0 PA1 PA5 PA6
                           PA11 PA15 */
  GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1|GPIO_PIN_5|GPIO_PIN_6
                          |GPIO_PIN_11|GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : ACT_Test_Pin ACT_Pin ACT_I2C_Pin LPD_Pin */
  GPIO_InitStruct.Pin = ACT_Test_Pin|ACT_Pin|ACT_I2C_Pin|LPD_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pins : GPO_Pin ALERT_Pin */
  GPIO_InitStruct.Pin = GPO_Pin|ALERT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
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
	if (GPIO_Pin == GPO_Pin) {
		gpo_state = 1;
	}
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
