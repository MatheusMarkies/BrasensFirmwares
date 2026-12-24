/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2024 STMicroelectronics.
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
#include "math.h"
#include "string.h"
#include "stdio.h"
#include <stdbool.h>
#include <string.h>
#include "FRAM.h"
#include "MAX17048.h"
#include "MCP9808.h"
#include "BrasensFirmware.h"
#include "SensorJournal.h"
#include "SensorMeasurements.h"
#include "CaptureProtocolV2.h"
#include "NetworkSensor.h"
#include "SensorPower.h"
#include "SensorCaptureSchedule.h"
#ifndef BRASENS_NETWORK_ENABLED
#define BRASENS_NETWORK_ENABLED 1
#endif
/* The addressed pilot uses v2 capture identities. A legacy drain image must
   explicitly select NETWORK_ENABLED=0 and CAPTURE_PROTOCOL_V2=0. */
#ifndef BRASENS_CAPTURE_PROTOCOL_V2
#define BRASENS_CAPTURE_PROTOCOL_V2 BRASENS_NETWORK_ENABLED
#endif
extern IWDG_HandleTypeDef hiwdg;
#define SENSOR_V2_SERVICE() HAL_IWDG_Refresh(&hiwdg)
#include "SensorJournalV2.h"
#ifndef BRASENS_SENSOR_ADAPTIVE
#define BRASENS_SENSOR_ADAPTIVE 1
#endif
#define SENSOR_ADAPTIVE_SERVICE() HAL_IWDG_Refresh(&hiwdg)
#include "SensorAdaptive.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#define ACC_DATA_RATE 25600

#define KX122_DEVICE_ADDRESS_1E   (0x1E)    // 7bit Address
#define KX122_DEVICE_ADDRESS_1F   (0x1F)    // 7bit Address
#define KX122_WAI_VAL             (0x1B)

#define KX122_XOUT_L              (0x06)
#define KX122_WHO_AM_I            (0x0F)
#define KX122_CNTL1               (0x18)
#define KX122_ODCNTL              (0x1B)

#define KX122_CNTL1_TPE           (1 << 0)
#define KX122_CNTL1_WUFE          (1 << 1)
#define KX122_CNTL1_TDTE          (1 << 2)
#define KX122_CNTL1_GSELMASK      (0x18)
#define KX122_CNTL1_GSEL_2G       (0x00)
#define KX122_CNTL1_GSEL_4G       (0x08)
#define KX122_CNTL1_GSEL_8G       (0x10)
#define KX122_CNTL1_DRDYE         (1 << 5)
#define KX122_CNTL1_RES           (1 << 6)
#define KX122_CNTL1_PC1           (1 << 7)

#define KX122_ODCNTL_OSA_50HZ     (2)
#define KX122_ODCNTL_LPRO         (1 << 6)
#define KX122_IIR_BYPASS          (1 << 7)

#define KX122_CNTL1_VAL           (KX122_CNTL1_RES | KX122_CNTL1_GSEL_8G | KX122_CNTL1_DRDYE)
#define KX122_ODCNTL_VAL          (0x0C) // 3200 Hz

#define BUF_CNTL1 0x3A
#define BUF_CNTL2 0x3B
#define BUF_STATUS_1 0x3C
#define BUF_STATUS_2 0x3D
#define BUF_CLEAR 0x3E
#define BUF_READ 0x3F

#define KX122_CS_PORT GPIOB
#define KX122_CS_PIN GPIO_PIN_12

unsigned short _g_sens;

typedef struct {
	float x;
	float y;
	float z;
} Vibration;

#include "LORA.h"

#define SAMPLES 4096
#define CHUNK_SIZE 300
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#ifndef BRASENS_SENSOR_KEY
#define BRASENS_SENSOR_KEY "1111B"
#endif
_Static_assert(sizeof(BRASENS_SENSOR_KEY)==6,"Factory sensor code must contain five characters");
const char SENSOR_KEY[7] = BRASENS_SENSOR_KEY;

#define ACCEL_BUFFER_SIZE 32
volatile Vibration vibration_transient_buffer[ACCEL_BUFFER_SIZE];
volatile uint16_t buffer_head = 0;
volatile uint16_t buffer_tail = 0;

volatile uint16_t total_samples_processed = 0;
volatile uint16_t total_samples_registred = 0;
/* Read-only diagnostic state through SWD; no serial connection is required.
 * phase, last FIFO register bytes, successful samples, max FIFO-read us,
 * last HAL result, reserved, capture start tick, capture end tick. */
volatile uint32_t captureDiagnostics[8];

int current_package_to_send = 0;
volatile bool ack_received = false;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
static HAL_StatusTypeDef KX122_WriteRegister(SPI_HandleTypeDef *hspi,
		uint8_t reg, uint8_t value);
static HAL_StatusTypeDef KX122_ReadRegister(SPI_HandleTypeDef *hspi,
		uint8_t reg, uint8_t *data);
static HAL_StatusTypeDef KX122_ReadRegisters(SPI_HandleTypeDef *hspi,
		uint8_t reg, uint8_t *data, uint16_t length);
static HAL_StatusTypeDef KX122_ReadBuffer(SPI_HandleTypeDef *hspi,
		uint8_t *buffer, uint16_t size);
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

IWDG_HandleTypeDef hiwdg;
RTC_HandleTypeDef hrtc;

SPI_HandleTypeDef hspi1;
SPI_HandleTypeDef hspi2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim6;
TIM_HandleTypeDef htim21;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static uint8_t sensorRtcInitialized;
#define MAX(x, y) (((x) > (y)) ? (x) : (y))
#define MIN(x, y) (((x) < (y)) ? (x) : (y))

Transmission_Data data;
Transmission_VibrationPackage vibrationPackage;
FRAM_Metadata metadata;
LoRa myLoRa;

uint32_t last_try_sending_timestamp;

uint32_t sampling_period_us;
uint32_t data_sender_period;
uint32_t last_read_timestamp;

uint32_t package_factor = 0;
uint32_t acc_sample_factor = 0;

uint32_t sizeInBytes = 0;
volatile uint8_t process_data_values = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_SPI2_Init(void);
static void MX_IWDG_Init(void);
static void MX_RTC_Init(void);
static void MX_TIM6_Init(void);
static void MX_TIM21_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
void setup(void);
void loop(void);
void DEBUG_PRINT_REGISTER(uint8_t reg, uint8_t data);
void printFloat(double value);
void buffer_add_sample(Vibration new_sample);
static void Sensor_WorkLoop(void);
static uint8_t sensorAccelSleeping;
static uint8_t sensorRadioReady;
static uint32_t sensorRadioRetryDue;
uint8_t sensor_ok = 0;
static uint32_t sensorHardwareRetryDue;
static SensorCaptureSchedule sensorCaptureSchedule={.first=1};
#if BRASENS_CAPTURE_PROTOCOL_V2 && BRASENS_SENSOR_ADAPTIVE
static SensorAdaptiveState adaptiveState;
static SensorSpectrumWorkspace spectrumWorkspace;
static SensorSpectrumResult spectrumResult;
static uint8_t adaptiveLoaded;
static uint64_t captureRtcUnits;
#endif
static HAL_StatusTypeDef Sensor_AccelActive(uint8_t active);
static int Sensor_RadioInit(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
void DEBUG_PRINT(const char *msg) {
#if BRASENS_SENSOR_DEBUG
	static char final_msg[256];
	snprintf(final_msg, sizeof(final_msg), "[S] %s", msg);
	HAL_UART_Transmit(&huart1, (uint8_t*) final_msg, strlen(final_msg), 100); // Timeout menor
#else
    (void)msg;
#endif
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
  MX_USART1_UART_Init();
  MX_I2C1_Init();
  MX_SPI1_Init();
  MX_SPI2_Init();
  MX_RTC_Init();
  MX_IWDG_Init();
  MX_TIM6_Init();
  MX_TIM21_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
	HAL_TIM_Base_Start(&htim2);
    if(sensorRtcInitialized && SensorTime_Init(&hrtc,&hiwdg))SensorPower_Init(&hrtc,&hiwdg);
    else {SensorPower_Init(NULL,&hiwdg);DEBUG_PRINT("RTC unavailable: deep STOP disabled\r\n");}
	setup();
#if BRASENS_SENSOR_LOWPOWER
    if(sensor_ok && Sensor_AccelActive(0)!=HAL_OK)DEBUG_PRINT("Accelerometer standby failed\r\n");
#endif
    if(SensorTime_RtcReady()) {
        char rtcMessage[80];snprintf(rtcMessage,sizeof(rtcMessage),"LowPower=%u RTC LSI=%lu Hz STOP<=%u ms\r\n",
            BRASENS_SENSOR_LOWPOWER,(unsigned long)SensorTime_LsiHz(),BRASENS_SENSOR_STOP_MAX_MS);DEBUG_PRINT(rtcMessage);
    }
#if defined(BRASENS_SENSOR_POWER_DIAGNOSTIC) && BRASENS_SENSOR_POWER_DIAGNOSTIC
    DEBUG_PRINT("POWER DIAGNOSTIC: no TX/RX, no acquisition, FRAM preserved; sensor=");
    DEBUG_PRINT(SENSOR_KEY);DEBUG_PRINT("\r\n");
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
		/* Enviar string "hello world" pelo UART1 */
		loop();
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
	}
  /* USER CODE END 3 */
}

static void MX_RTC_Init(void) {
    /* USER CODE BEGIN RTC_Init 0 */
    /* Keep clock/calendar policy in the independent module across regeneration. */
    sensorRtcInitialized=SensorTime_InitRtc(&hrtc);
    return;
    /* USER CODE END RTC_Init 0 */
    /* USER CODE BEGIN RTC_Init 1 */
    /* USER CODE END RTC_Init 1 */
    /* USER CODE BEGIN RTC_Init 2 */
    /* USER CODE END RTC_Init 2 */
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  /* Preserve the factory calibration. The previous manual trim (25) made
   * sensor uptime run about 2.85% fast against host monotonic time. */
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_0) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_SYSCLK;
  PeriphClkInit.I2c1ClockSelection = RCC_I2C1CLKSOURCE_SYSCLK;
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
  hi2c1.Init.Timing = 0x00700619; /* HSI 16 MHz, conservative Fast-mode <=400 kHz. */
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

  /** I2C Fast mode Plus enable
  */
  HAL_I2CEx_EnableFastModePlus(I2C_FASTMODEPLUS_I2C1);
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief IWDG Initialization Function
  * @param None
  * @retval None
  */
static void MX_IWDG_Init(void)
{

  /* USER CODE BEGIN IWDG_Init 0 */

  /* USER CODE END IWDG_Init 0 */

  /* USER CODE BEGIN IWDG_Init 1 */

  /* USER CODE END IWDG_Init 1 */
  hiwdg.Instance = IWDG;
  hiwdg.Init.Prescaler = IWDG_PRESCALER_4;
  hiwdg.Init.Window = 4095;
  hiwdg.Init.Reload = 4095;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief SPI1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI1_Init(void)
{

  /* USER CODE BEGIN SPI1_Init 0 */

  /* USER CODE END SPI1_Init 0 */

  /* USER CODE BEGIN SPI1_Init 1 */

  /* USER CODE END SPI1_Init 1 */
  /* SPI1 parameter configuration*/
  hspi1.Instance = SPI1;
  hspi1.Init.Mode = SPI_MODE_MASTER;
  hspi1.Init.Direction = SPI_DIRECTION_2LINES;
  hspi1.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi1.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi1.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi1.Init.NSS = SPI_NSS_SOFT;
  hspi1.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi1.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi1.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi1.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi1.Init.CRCPolynomial = 7;
  if (HAL_SPI_Init(&hspi1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI1_Init 2 */

  /* USER CODE END SPI1_Init 2 */

}

/**
  * @brief SPI2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_SPI2_Init(void)
{

  /* USER CODE BEGIN SPI2_Init 0 */

  /* USER CODE END SPI2_Init 0 */

  /* USER CODE BEGIN SPI2_Init 1 */

  /* USER CODE END SPI2_Init 1 */
  /* SPI2 parameter configuration*/
  hspi2.Instance = SPI2;
  hspi2.Init.Mode = SPI_MODE_MASTER;
  hspi2.Init.Direction = SPI_DIRECTION_2LINES;
  hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
  hspi2.Init.NSS = SPI_NSS_SOFT;
  hspi2.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_2;
  hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi2.Init.CRCPolynomial = 7;
  if (HAL_SPI_Init(&hspi2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SPI2_Init 2 */

  /* USER CODE END SPI2_Init 2 */

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 15; /* HSI/APB1 16 MHz -> 1 MHz elapsed-time counter. */
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_DISABLE;
  sSlaveConfig.InputTrigger = TIM_TS_ITR0;
  if (HAL_TIM_SlaveConfigSynchro(&htim2, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief TIM6 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM6_Init(void)
{

  /* USER CODE BEGIN TIM6_Init 0 */

  /* USER CODE END TIM6_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM6_Init 1 */

  /* USER CODE END TIM6_Init 1 */
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 31;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = 38;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim6, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM6_Init 2 */

  /* USER CODE END TIM6_Init 2 */

}

/**
  * @brief TIM21 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM21_Init(void)
{

  /* USER CODE BEGIN TIM21_Init 0 */

  /* USER CODE END TIM21_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM21_Init 1 */

  /* USER CODE END TIM21_Init 1 */
  htim21.Instance = TIM21;
  htim21.Init.Prescaler = 31;
  htim21.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim21.Init.Period = 38;
  htim21.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim21.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim21) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim21, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim21, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM21_Init 2 */

  /* USER CODE END TIM21_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TRIG_GPIO_Port, TRIG_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, SPI2_CS_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_3, GPIO_PIN_RESET);

  /*Configure GPIO pins : ACC_INT1_Pin TEMP_ALERT_Pin BAT_ALERT_Pin */
  GPIO_InitStruct.Pin = ACC_INT1_Pin|TEMP_ALERT_Pin|BAT_ALERT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : DIO_Pin */
  GPIO_InitStruct.Pin = DIO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DIO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : TRIG_Pin NSS_Pin */
  GPIO_InitStruct.Pin = TRIG_Pin|NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* Leave radio reset floating for its power-on reset sequence. */
  GPIO_InitStruct.Pin = LoRa_RST_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LoRa_RST_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : SPI2_CS_Pin PB3 */
  GPIO_InitStruct.Pin = SPI2_CS_Pin|GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
    HAL_NVIC_SetPriority(EXTI0_1_IRQn,1,0);HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/*
 * KX122.c
 *
 *  Created on: Jun 7, 2024
 *      Author: Matheus Markies
 */
HAL_StatusTypeDef KX122_Init(SPI_HandleTypeDef *hspi) {
	HAL_StatusTypeDef rc;
	unsigned char reg;
	unsigned char gsel;
	int i;

	rc = KX122_ReadRegister(hspi, KX122_WHO_AM_I, &reg);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't access KX122 \r\n");
		return (rc);
	}

	DEBUG_PRINT("KX122_WHO_AMI Register Value = 0x \r\n");
	DEBUG_PRINT_REGISTER(KX122_WHO_AM_I, reg);

	if (reg != KX122_WAI_VAL) {
		DEBUG_PRINT("Can't find KX122 \r\n");
		return HAL_ERROR;
	}

	reg = KX122_CNTL1_VAL;
	rc = KX122_WriteRegister(hspi, KX122_CNTL1, KX122_CNTL1_VAL);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't write KX122 CNTL1 register at first \r\n");
		return (rc);
	}

	reg = KX122_ODCNTL_VAL;
	rc = KX122_WriteRegister(hspi, KX122_ODCNTL, KX122_ODCNTL_VAL);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't write KX122 ODCNTL register \r\n");
		return (rc);
	}

	rc = KX122_ReadRegister(hspi, KX122_CNTL1, &reg);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't read KX122 CNTL1 register \r\n");
		return (rc);
	}
	gsel = reg & KX122_CNTL1_GSELMASK;

	reg |= KX122_CNTL1_PC1;
	rc = KX122_WriteRegister(hspi, KX122_CNTL1, reg);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't write KX122 CNTL1 register at second \r\n");
		return (rc);
	}

	switch (gsel) {
	case KX122_CNTL1_GSEL_2G:
		_g_sens = 16384;
		break;
	case KX122_CNTL1_GSEL_4G:
		_g_sens = 8192;
		break;
	case KX122_CNTL1_GSEL_8G:
		_g_sens = 4096;
		break;
	default:
		break;
	}

	return HAL_OK;
}

HAL_StatusTypeDef KX122_StartBuffer(SPI_HandleTypeDef *hspi) {
	HAL_StatusTypeDef rc;
	int8_t cntlreg;
	int8_t reg;

	rc = KX122_ReadRegister(hspi, KX122_CNTL1, &cntlreg);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't read KX122 CNTL1 register \r\n");
		return (rc);
	}

	DEBUG_PRINT_REGISTER(KX122_CNTL1, cntlreg);

	reg = 0x00;
	rc = KX122_WriteRegister(hspi, KX122_CNTL1, reg);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't write KX122 CNTL1 register \r\n");
		return (rc);
	}

	if (KX122_WriteRegister(hspi, BUF_CNTL2, 0xC0) != HAL_OK)
		return HAL_ERROR; // 16 bits FILO
	if (KX122_WriteRegister(hspi, BUF_CLEAR, 0x80) != HAL_OK)
		return HAL_ERROR; // Clear buffer

	//rc = KX122_WriteRegister(&hi2c1, BUF_CNTL1, 681);  // Set watermark level to 681 samples (3 axes per sample)

	rc = KX122_WriteRegister(hspi, KX122_CNTL1, cntlreg);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't write KX122 CNTL1 register \r\n");
		return (rc);
	}

	DEBUG_PRINT("Start buffer! \r\n");
	return HAL_OK;
}

HAL_StatusTypeDef KX122_ConfigFIFO(SPI_HandleTypeDef *hspi) {
    uint8_t cntlreg;
    KX122_ReadRegister(hspi, KX122_CNTL1, &cntlreg);

    // 1. Coloca o sensor em Standby (PC1 = 0) para alterar os registradores
    KX122_WriteRegister(hspi, KX122_CNTL1, 0x00);

    // 2. Limpa qualquer dado residual no buffer
    KX122_WriteRegister(hspi, BUF_CLEAR, 0x80);

    // 3. Configura Threshold para 300 amostras (300 = 0x012C)
    // BUF_CNTL1 recebe os 8 bits menos significativos (0x2C)
    KX122_WriteRegister(hspi, BUF_CNTL1, 0x2C);

    // 4. BUF_CNTL2: BUFE=1 (Habilita), BRES=1 (16-bit), BFIE=0, SMP9=0, SMP8=1, BUF_M[1:0]=00 (Modo FIFO)
    // Binário: 1100 0100 = 0xC4
    KX122_WriteRegister(hspi, BUF_CNTL2, 0xC4);

    // 5. Retorna ao modo de operação original
    KX122_WriteRegister(hspi, KX122_CNTL1, cntlreg);
    return HAL_OK;
}

HAL_StatusTypeDef KX122_ConfigFIFO_Interrupt(SPI_HandleTypeDef *hspi) {
    // 1. Standby obrigatório para alterar registradores internos
    if(KX122_WriteRegister(hspi, KX122_CNTL1, 0x00)!=HAL_OK) return HAL_ERROR;

    // 2. Registrador INC1 (0x1C): Habilita o pino físico INT1
    // IEN1=1 (Habilitado), IEA1=1 (Ativo Alto), IEL1=0 (Latched) -> 0x30
    if(KX122_WriteRegister(hspi, 0x1C, 0x30)!=HAL_OK) return HAL_ERROR;

    // 3. Registrador INC4 (0x1F): Roteia a interrupção do FIFO
    // WMI1=1 (Watermark no INT1) -> 0x20
    if(KX122_WriteRegister(hspi, 0x1F, 0x20)!=HAL_OK) return HAL_ERROR;

    // 4. Limpa qualquer lixo no buffer
    if(KX122_WriteRegister(hspi, BUF_CLEAR, 0x80)!=HAL_OK) return HAL_ERROR;

    // 5. BUF_CNTL1 (0x3A): Define o limiar (Threshold) do Watermark
    // 300 amostras = 0x012C. O byte LSB (0x2C) vai no BUF_CNTL1
    if(KX122_WriteRegister(hspi, BUF_CNTL1, 0x2C)!=HAL_OK) return HAL_ERROR;

    // 6. BUF_CNTL2 (0x3B): Liga o Buffer e define a resolução
    // BUFE=1, BRES=1 (16 bits), BFIE=0, SMP9=0, SMP8=1, Modo FIFO=00 -> 0xC4
    /* BUF_CNTL2 may only be changed in standby (PC1=0). Startup samples are
     * discarded with BUF_CLEAR after stabilization, with the ADC still active. */
    if(KX122_WriteRegister(hspi, BUF_CNTL2, 0xE4)!=HAL_OK) return HAL_ERROR;

    // 7. Retorna ao estado de operação forçadamente (PC1 = 1)
    uint8_t op_mode = KX122_CNTL1_VAL | (1 << 7);
    if(KX122_WriteRegister(hspi, KX122_CNTL1, op_mode)!=HAL_OK)return HAL_ERROR;
    /* This is the final PC1 transition. Waiting before this configuration would
     * not settle the actual acquisition. Retain the conservative 1300 ms limit
     * and keep the external ADC running while the MCU uses STOP. */
    /* RTC subsecond quantization is <=5.34 ms at the supported LSI minimum. */
    uint32_t deadline=SensorTime_NowMs()+1306U;
    while(SensorDeadline_Remaining(SensorTime_NowMs(),deadline)) {
        SensorPower_IdleUntil(deadline,SENSOR_POWER_IDLE);
        if(SensorDeadline_Remaining(SensorTime_NowMs(),deadline))SensorPower_WaitForInterrupt();
    }
    if(KX122_WriteRegister(hspi,BUF_CLEAR,0x80)!=HAL_OK)return HAL_ERROR;
    uint8_t interruptRelease;
    if(KX122_ReadRegister(hspi,0x17,&interruptRelease)!=HAL_OK)return HAL_ERROR;
    return HAL_OK;
}

HAL_StatusTypeDef KX122_GetBufferSize(SPI_HandleTypeDef *hspi, uint8_t *data) {
	HAL_StatusTypeDef rc;
	rc = KX122_ReadRegister(hspi, BUF_STATUS_1, data);
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't read KX122 BUF_STATUS_1 register \r\n");
	}
	return rc;
}

HAL_StatusTypeDef KX122_ReadBufferData(SPI_HandleTypeDef *hspi, float *data,
		int index) {
	HAL_StatusTypeDef rc;
	uint8_t bufferSize = 0;
	KX122_GetBufferSize(&hi2c1, bufferSize);
	uint8_t val[8];
	signed short acc[3];

	rc = KX122_ReadRegisters(hspi, BUF_READ, val, sizeof(val));
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't get KX122 accel value \r\n");
	}

	acc[0] = ((int16_t) val[index + 1] << 8) | (val[index]);
	acc[1] = ((int16_t) val[index + 3] << 8) | (val[index + 2]);
	acc[2] = ((int16_t) val[index + 5] << 8) | (val[index + 4]);

	// Convert LSB to g
	data[0] = (float) acc[0] / _g_sens;
	data[1] = (float) acc[1] / _g_sens;
	data[2] = (float) acc[2] / _g_sens;

	//printFloat(data[0]);
	//printFloat(data[1]);
	//printFloat(data[2]);

	return (rc);
}

#define MAX_FIFO_SAMPLES 681
#define TOTAL_SAMPLES 2048

HAL_StatusTypeDef KX122_ReadFIFOData(SPI_HandleTypeDef *hspi, float *data,
		uint16_t samples) {
	HAL_StatusTypeDef rc;
	uint8_t val[MAX_FIFO_SAMPLES * 6];
	uint16_t samples_to_read;
	uint16_t total_samples_read = 0;
	uint16_t index = 0;

	while (total_samples_read < samples) {
		samples_to_read =
				(samples - total_samples_read > MAX_FIFO_SAMPLES) ?
						MAX_FIFO_SAMPLES : (samples - total_samples_read);
		rc = KX122_ReadRegisters(hspi, BUF_READ, val, samples_to_read * 6);
		if (rc != HAL_OK) {
			DEBUG_PRINT("Can't get KX122 FIFO buffer value \r\n");
			return rc;
		}

		for (uint16_t i = 0; i < samples_to_read; i++) {
			int16_t acc_x = (int16_t) (val[i * 6 + 1] << 8 | val[i * 6]);
			int16_t acc_y = (int16_t) (val[i * 6 + 3] << 8 | val[i * 6 + 2]);
			int16_t acc_z = (int16_t) (val[i * 6 + 5] << 8 | val[i * 6 + 4]);

			data[index++] = (float) acc_x / _g_sens;
			data[index++] = (float) acc_y / _g_sens;
			data[index++] = (float) acc_z / _g_sens;
		}

		total_samples_read += samples_to_read;
	}
	return HAL_OK;
}

HAL_StatusTypeDef KX122_ReadAccelRaw(SPI_HandleTypeDef *hspi, VibrationRaw *vib) {
	HAL_StatusTypeDef rc;
	uint8_t val[6];

	// Lê apenas 6 bytes sequenciais começando do XOUT_L (0x06)
	rc = KX122_ReadRegisters(hspi, KX122_XOUT_L, val, 6);
	if (rc != HAL_OK) {
		return rc;
	}

	// Concatena os bytes (sem casting para float e sem divisão)
	vib->x = (int16_t)((val[1] << 8) | val[0]);
	vib->y = (int16_t)((val[3] << 8) | val[2]);
	vib->z = (int16_t)((val[5] << 8) | val[4]);

	return HAL_OK;
}

HAL_StatusTypeDef KX122_ReadAccelData(SPI_HandleTypeDef *hspi, float *data,
		Vibration *vib) {
	HAL_StatusTypeDef rc;
	uint8_t val[6];
	signed short acc[3];

	rc = KX122_ReadRegisters(hspi, KX122_XOUT_L, val, sizeof(val));
	if (rc != HAL_OK) {
		DEBUG_PRINT("Can't get KX122 accel value \r\n");
	}

	acc[0] = ((int16_t) val[1] << 8) | (val[0]);
	acc[1] = ((int16_t) val[3] << 8) | (val[2]);
	acc[2] = ((int16_t) val[5] << 8) | (val[4]);

	// Convert LSB to g
	data[0] = (float) acc[0] / _g_sens;
	data[1] = (float) acc[1] / _g_sens;
	data[2] = (float) acc[2] / _g_sens;

	vib->x = data[0];
	vib->y = data[1];
	vib->z = data[2];

	return (rc);
}

void DEBUG_PRINT_REGISTER(uint8_t reg, uint8_t data) {
	char buffer[50];
	snprintf(buffer, sizeof(buffer), "Register 0x%02X: 0x%02X \r\n", reg, data);
	DEBUG_PRINT(buffer);
}

void printInt16AsFloat(int16_t value) {
	float floatValue = (float) value;
	printFloat(floatValue);
}

HAL_StatusTypeDef KX122_CheckCommunication(SPI_HandleTypeDef *hspi) {
	uint8_t who_am_i;
	if (KX122_ReadRegister(hspi, 0x0F, &who_am_i) != HAL_OK) {
		return HAL_ERROR;
	}
	if (who_am_i != 0x1B) { // Assuming 0x1B is the correct response for WHO_AM_I
		return HAL_ERROR;
	}
	return HAL_OK;
}

uint32_t micros(void);
/* Dedicated SPI2 foreground reader. Every transmitted byte has a matching RX
 * read, including the command byte. No other code owns SPI2 during acquisition. */
HAL_StatusTypeDef KX122_ReadRegisters(SPI_HandleTypeDef *hspi,uint8_t reg,uint8_t *data,uint16_t length) {
    if(!hspi || hspi->Instance!=SPI2 || !data || !length) return HAL_ERROR;
    uint16_t began=(uint16_t)micros();HAL_StatusTypeDef status=HAL_OK;
    __HAL_SPI_ENABLE(hspi);
    HAL_GPIO_WritePin(KX122_CS_PORT,KX122_CS_PIN,GPIO_PIN_RESET);
    for(uint16_t i=0;i<=length;++i) {
        if(hspi->Instance->SR&(SPI_SR_OVR|SPI_SR_MODF)) { status=HAL_ERROR;break; }
        while(!(hspi->Instance->SR&SPI_SR_TXE)) {
            if((uint16_t)((uint16_t)micros()-began)>250U) { status=HAL_TIMEOUT;goto complete; }
        }
        *(volatile uint8_t*)&hspi->Instance->DR=i ? 0U : (uint8_t)(reg|0x80U);
        while(!(hspi->Instance->SR&SPI_SR_RXNE)) {
            if((uint16_t)((uint16_t)micros()-began)>250U) { status=HAL_TIMEOUT;goto complete; }
        }
        uint8_t received=*(volatile uint8_t*)&hspi->Instance->DR;
        if(i) data[i-1U]=received;
    }
    while(hspi->Instance->SR&SPI_SR_BSY) {
        if((uint16_t)((uint16_t)micros()-began)>250U) { status=HAL_TIMEOUT;break; }
    }
complete:
    HAL_GPIO_WritePin(KX122_CS_PORT,KX122_CS_PIN,GPIO_PIN_SET);
    if(status!=HAL_OK) __HAL_SPI_CLEAR_OVRFLAG(hspi);
    return status;
}
static HAL_StatusTypeDef KX122_ReadRegister(SPI_HandleTypeDef *hspi,uint8_t reg,uint8_t *data) {
    return KX122_ReadRegisters(hspi,reg,data,1);
}

static HAL_StatusTypeDef KX122_WriteRegister(SPI_HandleTypeDef *hspi,
		uint8_t reg, uint8_t value) {
	HAL_StatusTypeDef status;
	uint8_t data[2] = { reg & 0x7F, value }; // Clear MSB to indicate write operation

	HAL_GPIO_WritePin(KX122_CS_PORT, KX122_CS_PIN, GPIO_PIN_RESET);

	status = HAL_SPI_Transmit(hspi, data, 2, 2);

	HAL_GPIO_WritePin(KX122_CS_PORT, KX122_CS_PIN, GPIO_PIN_SET);

	return status;
}

HAL_StatusTypeDef readTemperature(I2C_HandleTypeDef *hi2c, double *temperature) {
    HAL_IWDG_Refresh(&hiwdg);
    if(!temperature || MCP9808_Wake(hi2c)!=HAL_OK) return HAL_ERROR;
    /* Called after acquisition with the radio asleep. The external converter
     * continues running in MCU STOP; its 300 ms settling interval is retained. */
    uint32_t deadline=SensorTime_NowMs()+300U;
    while(SensorDeadline_Remaining(SensorTime_NowMs(),deadline)) {
        SensorPower_IdleUntil(deadline,SENSOR_POWER_IDLE);
        if(SensorDeadline_Remaining(SensorTime_NowMs(),deadline))SensorPower_WaitForInterrupt();
    }
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef status=MCP9808_ReadTemperature(hi2c,temperature);
    HAL_IWDG_Refresh(&hiwdg);
    if(MCP9808_Shutdown(hi2c)!=HAL_OK) DEBUG_PRINT("Temperature sensor shutdown failed\r\n");
    return status;
}

uint32_t micros() {
	return __HAL_TIM_GET_COUNTER(&htim2);
}
/* BUF_READ freezes new FIFO writes. Drain four XYZ sets immediately after a
 * fresh DRDY edge, with a measured 300 us budget from the earliest possible
 * edge (<312.5 us at 3200 Hz), including the previous unsuccessful status poll.
 * A SPI timeout, late transaction or full FIFO aborts the capture instead of
 * advertising a continuous sample rate for a waveform containing dropped data. */
static HAL_StatusTypeDef KX122_ReadFifoAligned(SPI_HandleTypeDef *hspi,uint8_t *out,uint16_t samples) {
    for(uint16_t done=0;done<samples;) {
        uint8_t status=0,release;
        uint16_t earliestEdge=(uint16_t)micros();
        if(KX122_ReadRegister(hspi,0x17,&release)!=HAL_OK) return HAL_ERROR;
        uint32_t wait=HAL_GetTick();uint16_t edgeBegan;
        do {
            HAL_IWDG_Refresh(&hiwdg);
            edgeBegan=(uint16_t)micros();
            if(KX122_ReadRegister(hspi,0x13,&status)!=HAL_OK) return HAL_ERROR;
            if(status&0x40U) return HAL_ERROR; /* BFI: the FIFO filled and stopped collecting. */
            if(HAL_GetTick()-wait>5U) return HAL_TIMEOUT;
            if(!(status&0x10U)) earliestEdge=edgeBegan;
        } while(!(status&0x10U));
        uint16_t count=MIN(4U,samples-done);
        HAL_StatusTypeDef readStatus=KX122_ReadRegisters(hspi,BUF_READ,out+done*6U,count*6U);
        captureDiagnostics[4]=readStatus;
        if(readStatus!=HAL_OK) return HAL_ERROR;
        uint16_t duration=(uint16_t)((uint16_t)micros()-earliestEdge);
        if(duration>captureDiagnostics[3]) captureDiagnostics[3]=duration;
        if(duration>300U) return HAL_TIMEOUT;
        done+=count;
    }
    return HAL_OK;
}

void delayMicroseconds(uint32_t us) {
	/* contador de 16 bits: mascarar a diferenca (us deve ser < 65535) */
	uint16_t start = (uint16_t) micros();
	while ((uint16_t) ((uint16_t) micros() - start) < us) {
		__NOP(); // Prevents optimization that might remove the loop
	}
}

void printFloat(double value) {
	char buffer[50];
	snprintf(buffer, sizeof(buffer), "%.2f\r\n", value);
	DEBUG_PRINT(buffer);
}

uint16_t address = 0;

unsigned long writeMicroseconds;
int current_sample = 0;

// Em main.c ou stm32l0xx_it.c
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim) {
	if (htim->Instance == TIM21) {
		/*
		 if (total_samples_processed < SAMPLES) {

		 uint16_t next_head = (buffer_head + 1) % ACCEL_BUFFER_SIZE;
		 if (next_head != buffer_tail) {
		 KX122_ReadAccelData(&hspi2, (float*) &accel_buffer[buffer_head],
		 NULL);
		 buffer_head = next_head;
		 }
		 } else {
		 HAL_TIM_Base_Stop_IT(&htim21);
		 current_state = STATE_PROCESSING;
		 }
		 */
	}
}

void reset_FRAM_and_start_processing() {
	FRAM_Format(&hi2c1, &metadata);

	float accel[3];
	data.rms_accel[0] = 0.0;
	data.rms_accel[1] = 0.0;
	data.rms_accel[2] = 0.0;

	data.rms_vel[0] = 0.0;
	data.rms_vel[1] = 0.0;
	data.rms_vel[2] = 0.0;
}

#define GRAVITY_MS2 9.80665f
#define DC_ALPHA    0.995f   /* passa-alta ~0.8 Hz @ 1024 Hz: remove gravidade/offset */
#define VEL_LEAK    0.999f   /* integrador com fuga: evita drift acumulado */

static float accel_dc[3] = { 0 };
static float vel_integ[3] = { 0 };

void read_vibration() {
	float accel[3];
	Vibration vibration;

	if ((uint16_t) (micros() - last_read_timestamp) >= sampling_period_us) {
		last_read_timestamp = micros();

		KX122_ReadAccelData(&hspi2, accel, &vibration);

		data.rms_accel[0] += (vibration.x * vibration.x);
		data.rms_accel[1] += (vibration.y * vibration.y);
		data.rms_accel[2] += (vibration.z * vibration.z);

		buffer_add_sample(vibration);

		float a[3] = { vibration.x, vibration.y, vibration.z };
		float dt = (float) sampling_period_us * 1e-6f;

		if (total_samples_registred == 0) {
			/* semente do filtro DC com a primeira amostra do ciclo */
			accel_dc[0] = a[0];
			accel_dc[1] = a[1];
			accel_dc[2] = a[2];
			vel_integ[0] = vel_integ[1] = vel_integ[2] = 0.0f;
		}

		for (int i = 0; i < 3; i++) {
			/* remove componente DC (gravidade + offset) */
			accel_dc[i] = DC_ALPHA * accel_dc[i] + (1.0f - DC_ALPHA) * a[i];
			float a_ac = (a[i] - accel_dc[i]) * GRAVITY_MS2; /* g -> m/s^2 */

			/* integracao retangular com fuga anti-drift -> m/s */
			vel_integ[i] = vel_integ[i] * VEL_LEAK + a_ac * dt;

			data.rms_vel[i] += vel_integ[i] * vel_integ[i];
		}

		total_samples_registred++;
	}

}
volatile uint16_t vibration_item_count = 0;

void format_direct_vibration_buffer() {
	vibration_item_count = 0;
	DEBUG_PRINT("Buffer de vibração (direto) formatado.\r\n");
}

void buffer_add_sample(Vibration new_sample) {
	if (vibration_item_count >= ACCEL_BUFFER_SIZE) {
		DEBUG_PRINT("ERRO: Buffer de vibração cheio!\r\n");
		return;
	}

	vibration_transient_buffer[vibration_item_count] = new_sample;

	vibration_item_count++;
}

void buffer_remove_sample(Vibration *sample_out) {
	if (vibration_item_count == 0) {
		return;
	}

	*sample_out = vibration_transient_buffer[0];

	vibration_item_count--;

	if (vibration_item_count > 0) {
		memmove((void*) &vibration_transient_buffer[0],
				(void*) &vibration_transient_buffer[1],
				vibration_item_count * sizeof(Vibration));
	}
}

void processing_data_in_FRAM(Vibration vibration) {
	uint16_t address = sizeof(float) * total_samples_processed;

	FRAM_WriteFloat(&hi2c1, &metadata, address + SAMPLES * 0 * sizeof(float),
			sqrt(
					vibration.x * vibration.x + vibration.z * vibration.z
							+ vibration.y * vibration.y));

	total_samples_processed++;
}

void I2C_Scan() {
	char msg[64];
	HAL_StatusTypeDef result;
	uint8_t i;

	DEBUG_PRINT("Scanning I2C bus:\r\n");

	for (i = 1; i < 128; i++) {

		result = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t) (i << 1), 1, 10);
		if (result == HAL_OK) {
			snprintf(msg, sizeof(msg), "Device found at 0x%02X\r\n", i);
			DEBUG_PRINT(msg);
		} else {

		}
	}
	DEBUG_PRINT("I2C scan completed.\r\n");
}

uint32_t readMilliseconds = 0;
void setup() {
	DEBUG_PRINT("Setup...\r\n");
	/* Capture reset flags before clearing them; preserve the watchdog itself. */
	uint32_t reset_flags = RCC->CSR;
	char reset_msg[128];
	snprintf(reset_msg, sizeof(reset_msg),
		"Reset CSR=0x%08lX IWDG=%u POR=%u PIN=%u SW=%u\r\n",
		(unsigned long)reset_flags,
		(unsigned)((reset_flags & RCC_CSR_IWDGRSTF) != 0U),
		(unsigned)((reset_flags & RCC_CSR_PORRSTF) != 0U),
		(unsigned)((reset_flags & RCC_CSR_PINRSTF) != 0U),
		(unsigned)((reset_flags & RCC_CSR_SFTRSTF) != 0U));
	DEBUG_PRINT(reset_msg);
	__HAL_RCC_CLEAR_RESET_FLAGS();
	HAL_IWDG_Refresh(&hiwdg);

	//I2C_Scan();
	//DEBUG_PRINT("\r\n");

	if (KX122_Init(&hspi2) == HAL_OK) {
		DEBUG_PRINT("KX122 Ready\r\n");
		sensor_ok = 1;
	} else {
		DEBUG_PRINT("Error in KX122 connection\r\n");
		sensor_ok = 0;
	}

	HAL_IWDG_Refresh(&hiwdg);
	if (MCP9808_Init(&hi2c1) == HAL_OK) {
		DEBUG_PRINT("MCP9808 Ready\r\n");
#if BRASENS_SENSOR_LOWPOWER
        if(MCP9808_Shutdown(&hi2c1)!=HAL_OK)DEBUG_PRINT("Temperature standby failed\r\n");
#endif
    } else
		DEBUG_PRINT("Error in MCP9808 connection\r\n");

	HAL_IWDG_Refresh(&hiwdg);
	if (MAX17048_Init(&hi2c1) == HAL_OK)
		DEBUG_PRINT("MAX17048 Ready\r\n");
	else
		DEBUG_PRINT("Error in MAX17048 connection\r\n");

	HAL_IWDG_Refresh(&hiwdg);
	if (FRAM_Init(&hi2c1) == HAL_OK)
		DEBUG_PRINT("FRAM Ready\r\n");
	else
		DEBUG_PRINT("Error in FRAM connection\r\n");

	DEBUG_PRINT("Ready!\r\n");

	myLoRa = newLoRa();
	myLoRa.CS_port         = NSS_GPIO_Port;
	myLoRa.CS_pin          = NSS_Pin;
	myLoRa.reset_port      = LoRa_RST_GPIO_Port;
	myLoRa.reset_pin       = LoRa_RST_Pin;
	myLoRa.DIO0_port       = DIO_GPIO_Port;
	myLoRa.DIO0_pin        = DIO_Pin;
	myLoRa.hSPIx           = &hspi1;

	myLoRa.frequency             = 915;             // default = 433 MHz
	myLoRa.spredingFactor        = SF_7;            // default = SF_7
	myLoRa.bandWidth             = BW_125KHz;       // default = BW_125KHz
	myLoRa.crcRate               = CR_4_5;          // default = CR_4_5
	myLoRa.power                 = POWER_14db;      // Reduzido para evitar reset da placa (Brownout)
	myLoRa.overCurrentProtection = 100;             // default = 100 mA
	myLoRa.preamble              = 8;               // default = 8;

    Sensor_RadioInit();

	if (KX122_CheckCommunication(&hspi2) == HAL_OK)
		DEBUG_PRINT("WHO I AM KX122 Ready\r\n");

	FRAM_InitMetadata(&metadata);

	package_factor = 1
			* ceil((float) (SAMPLES) / (float) TRANSMISSION_DATA_PACKAGE);

	acc_sample_factor = floor((float) ACC_DATA_RATE / (float) SAMPLES);
	sampling_period_us = round(1000000 * (1.0 / (float) SAMPLES)); //488.28

	DEBUG_PRINT("package_factor:\r\n");
	printFloat(package_factor);
	DEBUG_PRINT("data_sender_period:\r\n");
	printFloat(data_sender_period);
	DEBUG_PRINT("sampling_period_us:\r\n");
	printFloat(sampling_period_us);
	DEBUG_PRINT("acc_sample_factor:\r\n");
	printFloat(acc_sample_factor);
	DEBUG_PRINT("\r\n");
	HAL_IWDG_Refresh(&hiwdg);

	sizeInBytes = FRAM_MEMORY_SIZE;

	readMilliseconds = -data_sender_period;
}

int current_package = 0;
int axis = 0;

int trySending = 0;
int tryCount = 0;
void readAndSendFRAMData() {
	int start = TRANSMISSION_DATA_PACKAGE * current_package;
	int end = start + TRANSMISSION_DATA_PACKAGE;
	int realEnd = MIN(end, SAMPLES);

	/* Envia a tag de INÍCIO e o cabeçalho no primeiro pacote do ciclo */
	if (current_package == 0) {
		const char *start_tag = "<START_CSV>\r\nIndex,X_g,Y_g,Z_g\r\n";
		//HAL_UART_Transmit(&huart1, (uint8_t*) start_tag, strlen(start_tag),
		//		1000);
	}

	for (int i = start; i < end; i++) {
		if (i < realEnd) {
			Vibration vib = { 0.0f, 0.0f, 0.0f };
			uint16_t address = i * sizeof(Vibration);

			if (address < metadata.nextFreeAddress) {
				FRAM_ReadStruct(&hi2c1, address, &vib, sizeof(Vibration));

				/* Formata os 3 eixos como texto e envia via USART1 */
				char buffer[64];
				//snprintf(buffer, sizeof(buffer), "%d,%.4f,%.4f,%.4f\r\n", i,
				//		vib.x, vib.y, vib.z);
				//HAL_UART_Transmit(&huart1, (uint8_t*) buffer, strlen(buffer),
				//		100);
			}
		}
	}

	/* Envia o RMS nas últimas linhas do CSV e a tag de TÉRMINO */
	if (current_package == (package_factor - 1)) {
		char rms_buffer[256];
		//snprintf(rms_buffer, sizeof(rms_buffer),
		//		"RMS_Accel,%.4f,%.4f,%.4f\r\nRMS_Vel,%.4f,%.4f,%.4f\r\n<END_CSV>\r\n",
		//		data.rms_accel[0], data.rms_accel[1], data.rms_accel[2],
		//		data.rms_vel[0], data.rms_vel[1], data.rms_vel[2]);
		//HAL_UART_Transmit(&huart1, (uint8_t*) rms_buffer, strlen(rms_buffer),
		//		1000);
	}

	current_package++;
}

uint8_t nack_buffer[12];
uint8_t rx_nack_package_size = 0;
uint8_t lora_nack_detected = 0;
volatile uint8_t watermark_flag = 0;

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if(GPIO_Pin==DIO_Pin)SensorPower_RadioEvent();
    if (GPIO_Pin == ACC_INT1_Pin) {
        watermark_flag = 1; // Sinaliza ao loop principal que o FIFO encheu
    }
}

void HAL_RTCEx_WakeUpTimerEventCallback(RTC_HandleTypeDef *rtc) {
    if(rtc==&hrtc)SensorPower_RtcEvent();
}

void sampling() {
	if (process_data_values == 0) {
		data.rms_accel[0] = sqrt(data.rms_accel[0] / SAMPLES);
		data.rms_accel[1] = sqrt(data.rms_accel[1] / SAMPLES);
		data.rms_accel[2] = sqrt(data.rms_accel[2] / SAMPLES);

		data.rms_vel[0] = sqrt((data.rms_vel[0] * 1000) / SAMPLES);
		data.rms_vel[1] = sqrt((data.rms_vel[1] * 1000) / SAMPLES);
		data.rms_vel[2] = sqrt((data.rms_vel[2] * 1000) / SAMPLES);

		char buffer[256];
		snprintf(buffer, sizeof(buffer),

		"RMS Accel: %.2f, %.2f, %.2f\r\nRMS Vel: %.4f, %.4f, %.4f\r\n",
				data.rms_accel[0], data.rms_accel[1], data.rms_accel[2],
				data.rms_vel[0], data.rms_vel[1], data.rms_vel[2]);

		DEBUG_PRINT(buffer);

		DEBUG_PRINT("Amostragem concluída.\r\n");
		process_data_values = 1;
	}
}

#if BRASENS_CAPTURE_PROTOCOL_V2
static SensorJournalV2 sensorJournal;
#else
static SensorJournal sensorJournal;
#endif
static uint8_t sensorJournalReady = 0, sensorJournalLoaded = 0;
static uint32_t nextRetryTimestamp = 0;
static uint32_t retryDelayMs = 5000;
static uint8_t retryWaiting = 0;
#if BRASENS_NETWORK_ENABLED
static NetworkSensor sensorNetwork;
static uint8_t sensorNetworkLoaded;
/* SWD: association phase, generation, verified, failures, owner UID words. */
volatile uint32_t networkDiagnostics[8];
static uint32_t SensorNetwork_Tick(void *context) {(void)context;return SensorTime_NowMs();}
static int SensorNetwork_Send(const uint8_t *frame,uint16_t length,void *context) {
    (void)context;HAL_IWDG_Refresh(&hiwdg);
    if(!sensorRadioReady)return 0;
    int sent=LoRa_transmit(&myLoRa,(uint8_t *)frame,(uint8_t)length,2000);
    LoRa_startReceiving(&myLoRa);return sent;
}
static uint16_t SensorNetwork_Receive(uint8_t *frame,uint16_t capacity,void *context) {
    (void)context;if(!(LoRa_read(&myLoRa,0x12)&0x40)){SensorPower_RadioConsumed();return 0;}
    uint16_t received=LoRa_receive(&myLoRa,frame,(uint8_t)capacity);
    SensorPower_RadioConsumed();
    LoRa_startReceiving(&myLoRa);return received;
}
static int SensorNetwork_Rssi(void *context) {
    (void)context;return NetworkPolicy_Rssi915(LoRa_read(&myLoRa,0x1a),(int8_t)LoRa_read(&myLoRa,0x19));
}
static void SensorNetwork_Service(void *context) {(void)context;SensorPower_WaitForInterrupt();}
static const NetworkSensorIO sensorNetworkIO={SensorNetwork_Tick,SensorNetwork_Send,SensorNetwork_Receive,
    SensorNetwork_Rssi,SensorNetwork_Service,NULL};
static void SensorNetwork_Diagnostics(void) {
    networkDiagnostics[0]=sensorNetwork.association.state.phase;
    networkDiagnostics[1]=sensorNetwork.association.state.radioGeneration;
    networkDiagnostics[2]=sensorNetwork.verified;networkDiagnostics[3]=sensorNetwork.failures;
    for(unsigned i=0;i<3;++i)networkDiagnostics[4+i]=Network_U32(sensorNetwork.association.state.gateway+i*4);
    networkDiagnostics[7]=sensorNetwork.association.ready;
}
#endif
static void Sensor_ScheduleRetry(void) {
    retryWaiting=1;nextRetryTimestamp=SensorTime_NowMs();retryDelayMs=5000;
#if BRASENS_NETWORK_ENABLED
    retryDelayMs+=NetworkPolicy_Random(&sensorNetwork.random)%1000U;
#endif
}
#if BRASENS_CAPTURE_PROTOCOL_V2
static uint64_t Sensor_AdaptiveUnits(void) {
    uint64_t units;
    if(SensorTime_RtcUnits(&units))return units;
    /* RUN-only fallback when the RTC is unavailable. A reset forces a new
     * reference rather than silently stretching the hourly deadline. */
    return ((uint64_t)SensorTime_NowMs()*SensorTime_LsiHz())/128000UL;
}
#if BRASENS_SENSOR_ADAPTIVE
static int Sensor_SpectrumRead(uint32_t address,void *out,uint16_t length,void *context) {
    return FRAM_ReadData((I2C_HandleTypeDef*)context,address,out,length)==HAL_OK;
}
static int Sensor_SpectrumWrite(uint32_t address,const void *bytes,uint16_t length,void *context) {
    /* Analysis scratch writes can never modify the sealed XYZ or journals. */
    if(address<SENSOR_ADAPTIVE_FFT_BASE || address+length>SENSOR_ADAPTIVE_BANDS_BASE+SENSOR_SPECTRUM_BANDS_BYTES)return 0;
    return FRAM_WriteData((I2C_HandleTypeDef*)context,NULL,address,bytes,length)==HAL_OK;
}
static void Sensor_SpectrumService(void *context) {(void)context;HAL_IWDG_Refresh(&hiwdg);}
static const SensorSpectrumIO spectrumIO={Sensor_SpectrumRead,Sensor_SpectrumWrite,Sensor_SpectrumService,&hi2c1};
static int Sensor_FinishAdaptiveAnalysis(void) {
    SensorSpectrumConfig config=SensorSpectrum_DefaultConfig((uint32_t)sensorJournal.summary.sensitivity);
    CaptureV2Metrics metrics;int full=0;
    DEBUG_PRINT("Analyzing sealed XYZ; acquisition reference held until full server receipt\r\n");
    if(SensorSpectrum_Analyze(&spectrumIO,&config,0,SENSOR_ADAPTIVE_FFT_BASE,SENSOR_ADAPTIVE_ENERGY_BASE,
                             SENSOR_ADAPTIVE_BANDS_BASE,&spectrumWorkspace,&spectrumResult)!=SENSOR_SPECTRUM_OK ||
       !SensorAdaptive_Prepare(&hi2c1,&adaptiveState,&spectrumIO,&config,&spectrumResult,&sensorJournal.summary,
                               SensorV2_AnalysisUnits(&sensorJournal),Sensor_AdaptiveUnits(),&metrics,&full) ||
       !SensorV2_FinishAnalysis(&hi2c1,&sensorJournal,&metrics,full)) {
        sensorJournalReady=0;DEBUG_PRINT("Analysis/feature journal uncertain; sealed XYZ retained for restart\r\n");return 0;
    }
    char text[120];snprintf(text,sizeof(text),"Adaptive capture: sequence=%lu full=%u reason=0x%04x ref=%lu/%lu\r\n",
        (unsigned long)sensorJournal.acquisitionSequence,(unsigned)full,(unsigned)metrics.reasonFlags,
        (unsigned long)metrics.referenceSession,(unsigned long)metrics.referenceSequence);DEBUG_PRINT(text);
    return 1;
}
#endif
static int SensorV2_ApplyReceipt(const uint8_t *packet,uint16_t length,const uint8_t *reply,uint16_t received) {
    if(packet[0]=='S' && CaptureV2_Valid(reply,received) && reply[0]=='P') {
        CaptureV2Identity id;CaptureV2_ReadIdentity(reply,received,&id);
        if(!memcmp(id.key,SENSOR_KEY,6)&&id.sequence==sensorJournal.session) {
            if(!SensorV2_Provision(&hi2c1,&sensorJournal,SENSOR_KEY,reply,received))sensorJournalReady=0;
            return 3;
        }
    }
    if(SensorV2_MetricsPending(&sensorJournal) &&
       CaptureV2_MetricsReceiptMatches(reply,received,sensorJournal.reserved+SENSOR_V2_METRICS_OFFSET,CAPTURE_V2_M_SIZE)) {
        if(!SensorV2_CommitMetrics(&hi2c1,&sensorJournal,reply,received))sensorJournalReady=0;
        return 3;
    }
    if(sensorJournal.pending && !SensorV2_Analyzing(&sensorJournal) && !SensorV2_MetricsPending(&sensorJournal) &&
       CaptureV2_CommitMatches(reply,received,&sensorJournal.summary)) {
#if BRASENS_SENSOR_ADAPTIVE
        if(SensorV2_Adaptive(&sensorJournal) &&
           !SensorAdaptive_CommitFull(&hi2c1,&adaptiveState,&sensorJournal.summary,SensorTime_LsiHz(),Sensor_AdaptiveUnits())) {
            sensorJournalReady=0;return 0;
        }
#endif
        if(!SensorV2_CommitRemote(&hi2c1,&sensorJournal,reply,received))sensorJournalReady=0;
        return 3;
    }
    if(CaptureV2_AckMatches(reply,received,packet,length,'R'))return 2;
    if(packet[0]=='V'&&CaptureV2_AckMatches(reply,received,packet,length,'A'))return 1;
    return 0;
}
#if BRASENS_NETWORK_ENABLED
/* Release transport/reassembly stack before a final receipt promotes the
 * persistent spectrum reference. Keep this boundary even with LTO enabled. */
__attribute__((noinline))
static int SensorV2_NetworkExchange(const uint8_t *packet,uint16_t length,uint8_t *reply,uint16_t *received) {
    int result=NetworkSensor_Exchange(&sensorNetwork,packet,length,&sensorNetworkIO,reply,received);
    SensorNetwork_Diagnostics();
    return result;
}
#endif
static int SensorV2_Exchange(const uint8_t *packet,uint16_t length) {
    if(!CaptureV2_Valid(packet,length)) return 0;
#if BRASENS_NETWORK_ENABLED
    uint8_t reply[24];uint16_t received;
    int result=SensorV2_NetworkExchange(packet,length,reply,&received);
    if(result==NETWORK_CUSTODY_PENDING)return result;
    return result?SensorV2_ApplyReceipt(packet,length,reply,received):0;
#else
    HAL_IWDG_Refresh(&hiwdg);
    if(!LoRa_transmit(&myLoRa,(uint8_t *)packet,(uint8_t)length,2000)) return 0;
    LoRa_startReceiving(&myLoRa);uint32_t began=HAL_GetTick();
    while(HAL_GetTick()-began<5000) {
        HAL_IWDG_Refresh(&hiwdg);
        if(LoRa_read(&myLoRa,0x12)&0x40) {
            uint8_t reply[CAPTURE_V2_C_SIZE+1];uint16_t received=LoRa_receive(&myLoRa,reply,sizeof(reply));
            LoRa_startReceiving(&myLoRa);
            int result=SensorV2_ApplyReceipt(packet,length,reply,received);if(result)return result;
        }
    }
    return 0;
#endif
}
static void Sensor_SendPending(void) {
    if(retryWaiting && SensorTime_NowMs()-nextRetryTimestamp<retryDelayMs) return;
    retryWaiting=0;uint8_t packet[CAPTURE_V2_MAX_FRAME];uint16_t length;
    if(SensorV2_NeedsSession(&sensorJournal)) length=CaptureV2_MakeS(packet,sizeof(packet),SENSOR_KEY,sensorJournal.session)?16:0;
    else length=SensorV2_ReadPacket(&hi2c1,&sensorJournal,packet,sizeof(packet));
    if(!length) { Sensor_ScheduleRetry();return; }
    int confirmed=SensorV2_Exchange(packet,length);LoRa_gotoMode(&myLoRa,SLEEP_MODE);
    if(confirmed==3) {
        DEBUG_PRINT(!sensorJournalReady ? "Server receipt journal uncertain; restart required\r\n" :
                    packet[0]=='M' ? "Metrics confirmation persisted\r\n" : "Server confirmation persisted\r\n");return;
    }
    if(confirmed==2) {
        if(!SensorV2_Replay(&hi2c1,&sensorJournal)) sensorJournalReady=0;
        DEBUG_PRINT("Mainboard requested replay: v2 capture preserved, restarting at sample 0\r\n");return;
    }
    if(!confirmed || confirmed==NETWORK_CUSTODY_PENDING) {
        Sensor_ScheduleRetry();
        char message[120];snprintf(message,sizeof(message),
            "No final receipt: type=%c result=%d session=%lu pending=%u; v2 data retained, retry scheduled\r\n",
            packet[0],confirmed,(unsigned long)sensorJournal.session,(unsigned)sensorJournal.pending);
        DEBUG_PRINT(message);return;
    }
    if(!SensorV2_AcknowledgePacket(&hi2c1,&sensorJournal)) sensorJournalReady=0;
}
static int SensorV2_SealCapture(uint32_t rawCrc) {
    CaptureV2Summary summary={0};memcpy(summary.identity.key,SENSOR_KEY,6);
    summary.identity.session=sensorJournal.session;summary.identity.sequence=sensorJournal.acquisitionSequence+1U;
    summary.samples=SAMPLES;summary.sampleRate=3200;summary.sensitivity=_g_sens;summary.rawCrc32=rawCrc;
    double temperature;
    if(readTemperature(&hi2c1,&temperature)==HAL_OK&&isfinite(temperature)) { summary.temperature=(float)temperature;summary.flags|=CAPTURE_V2_TEMPERATURE_VALID; }
    HAL_IWDG_Refresh(&hiwdg);
    if(MAX17048_ReadSOCPercent(&hi2c1,&summary.battery)==HAL_OK) summary.flags|=CAPTURE_V2_BATTERY_VALID;
#if BRASENS_SENSOR_ADAPTIVE
    if(!SensorV2_BeginAnalysis(&hi2c1,&sensorJournal,&summary,captureRtcUnits)) { sensorJournalReady=0;captureDiagnostics[0]=22;return 0; }
    if(!Sensor_FinishAdaptiveAnalysis())return 0;
#else
    if(!SensorV2_Begin(&hi2c1,&sensorJournal,&summary)) { sensorJournalReady=0;captureDiagnostics[0]=22;return 0; }
#endif
    captureDiagnostics[0]=4;DEBUG_PRINT("V2 capture persisted; awaiting final server confirmation\r\n");return 1;
}
#else
static int Sensor_SendConfirmed(const void *packet, uint16_t length) {
    if (!Delivery_Valid(packet, length)) return 0;
#if BRASENS_NETWORK_ENABLED
    uint8_t reply[24];uint16_t received;
    int result=NetworkSensor_Exchange(&sensorNetwork,packet,length,&sensorNetworkIO,reply,&received);
    SensorNetwork_Diagnostics();if(result!=1)return 0;
    if(Delivery_AckMatches(reply,received,packet,length))return 1;
    return Delivery_ReplayMatches(reply,received,packet,length)?2:0;
#else
    HAL_IWDG_Refresh(&hiwdg);
    if (!LoRa_transmit(&myLoRa, (uint8_t *)packet, (uint8_t)length, 2000)) return 0;
    LoRa_startReceiving(&myLoRa);
    uint32_t began = HAL_GetTick();
    while (HAL_GetTick() - began < 2000) {
        HAL_IWDG_Refresh(&hiwdg);
        if (LoRa_read(&myLoRa, 0x12) & 0x40) {
            uint8_t ack[DELIVERY_ACK_SIZE + 1];
            uint8_t received = LoRa_receive(&myLoRa, ack, sizeof(ack));
            if (Delivery_AckMatches(ack, received, packet, length)) return 1;
              if (Delivery_ReplayMatches(ack, received, packet, length)) return 2;
        }
    }
    return 0;
#endif
}
static void Sensor_SendPending(void) {
    if (retryWaiting && SensorTime_NowMs() - nextRetryTimestamp < retryDelayMs) return;
    retryWaiting = 0;
    int confirmed;
    if (sensorJournal.nextPacket < SENSOR_PACKET_COUNT) {
        Transmission_VibrationPackage packet;
        if (!SensorJournal_ReadPacket(&hi2c1, &sensorJournal, &packet)) {
            DEBUG_PRINT("FRAM capture CRC/read error; acquisition preserved\r\n");
            Sensor_ScheduleRetry();return;
        }
        confirmed = Sensor_SendConfirmed(&packet, sizeof(packet));
    } else {
        confirmed = Sensor_SendConfirmed(&sensorJournal.summary, sizeof(sensorJournal.summary));
    }
    LoRa_gotoMode(&myLoRa, SLEEP_MODE);
    if (confirmed == 2) {
        if (!SensorJournal_Replay(&hi2c1, &sensorJournal)) {
            sensorJournalReady = 0;
            DEBUG_PRINT("Replay journal write uncertain; restart to recover\r\n");
        } else {
            DEBUG_PRINT("Mainboard requested replay: acquisition preserved, restarting at sample 0\r\n");
        }
        return;
    }
    if (!confirmed) {
        DEBUG_PRINT("No matching durable ACK; packet retained, retry in 5s\r\n");
        Sensor_ScheduleRetry();return;
    }
    if (!SensorJournal_Acknowledge(&hi2c1, &sensorJournal)) {
        sensorJournalReady = 0;
        DEBUG_PRINT("Capture journal write uncertain; restart to recover\r\n");
        return;
    }
    char progress[64];
    snprintf(progress, sizeof(progress), "Durable ACK: %lu/%u packets\r\n", (unsigned long)sensorJournal.nextPacket, SENSOR_PACKET_COUNT + 1);
    DEBUG_PRINT(progress);
}
#endif

#if BRASENS_SENSOR_DEBUG
static void Sensor_RadioGpioProbe(void) {
    /* One read-only register transaction through GPIO, bypassing HAL SPI.
     * Sensor PCB: PA4=NSS, PA5=SCK, PA6=MISO, PA7=MOSI. */
    uint32_t mode=GPIOA->MODER,type=GPIOA->OTYPER,speed=GPIOA->OSPEEDR;
    uint32_t pull=GPIOA->PUPDR,outputs=GPIOA->ODR,spi=hspi1.Instance->CR1;
    uint8_t version=0,clockHigh=0,selectLow=0,mosiMatches=0;
    GPIO_InitTypeDef pins={0};__HAL_SPI_DISABLE(&hspi1);
    HAL_GPIO_WritePin(NSS_GPIO_Port,NSS_Pin,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET);
    pins.Pin=GPIO_PIN_5|GPIO_PIN_7;pins.Mode=GPIO_MODE_OUTPUT_PP;
    pins.Pull=GPIO_NOPULL;pins.Speed=GPIO_SPEED_FREQ_LOW;HAL_GPIO_Init(GPIOA,&pins);
    pins.Pin=GPIO_PIN_6;pins.Mode=GPIO_MODE_INPUT;HAL_GPIO_Init(GPIOA,&pins);
    HAL_GPIO_WritePin(NSS_GPIO_Port,NSS_Pin,GPIO_PIN_RESET);
    for(int bit=15;bit>=0;--bit) {
        unsigned data=(0x42FFU>>bit)&1U;
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_7,data?GPIO_PIN_SET:GPIO_PIN_RESET);
        HAL_Delay(1);HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET);HAL_Delay(1);
        uint32_t input=GPIOA->IDR;
        clockHigh+=!!(input&GPIO_PIN_5);selectLow+=!(input&GPIO_PIN_4);
        mosiMatches+=(!!(input&GPIO_PIN_7)==data);
        if(bit<8)version=(uint8_t)((version<<1)|!!(input&GPIO_PIN_6));
        HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET);HAL_IWDG_Refresh(&hiwdg);
    }
    HAL_GPIO_WritePin(NSS_GPIO_Port,NSS_Pin,GPIO_PIN_SET);
    GPIOA->MODER=mode;GPIOA->OTYPER=type;GPIOA->OSPEEDR=speed;GPIOA->PUPDR=pull;
    GPIOA->BSRR=(outputs&(GPIO_PIN_5|GPIO_PIN_7))|((~outputs&(GPIO_PIN_5|GPIO_PIN_7))<<16);
    hspi1.Instance->CR1=spi;
    char message[120];snprintf(message,sizeof(message),
        "LoRa GPIO probe: version=0x%02X SCKhi=%u/16 NSSlo=%u/16 MOSIok=%u/16 reset=%u\r\n",
        version,clockHigh,selectLow,mosiMatches,
        HAL_GPIO_ReadPin(LoRa_RST_GPIO_Port,LoRa_RST_Pin)==GPIO_PIN_SET);
    DEBUG_PRINT(message);HAL_IWDG_Refresh(&hiwdg);
}
#endif
static int Sensor_RadioInit(void) {
    sensorRadioReady=0;
    /* There is no valid response window while recovering an unavailable radio. */
    SensorPower_RadioConsumed();
    HAL_IWDG_Refresh(&hiwdg);DEBUG_PRINT("LoRa reset...\r\n");
    LoRa_reset(&myLoRa);
    HAL_IWDG_Refresh(&hiwdg);DEBUG_PRINT("LoRa init...\r\n");
    uint16_t status=LoRa_init(&myLoRa);
    HAL_IWDG_Refresh(&hiwdg);
    uint8_t version=LoRa_read(&myLoRa,RegVersion);
    uint8_t mode=LoRa_read(&myLoRa,RegOpMode);
    char message[120];snprintf(message,sizeof(message),
        "LoRa init status=%u version=0x%02X mode=0x%02X SPIstate=%u SPIerror=0x%08lX\r\n",
        (unsigned)status,version,mode,(unsigned)HAL_SPI_GetState(&hspi1),
        (unsigned long)HAL_SPI_GetError(&hspi1));
    DEBUG_PRINT(message);HAL_IWDG_Refresh(&hiwdg);
#if BRASENS_SENSOR_DEBUG
    static uint8_t probeDone;
    if(status!=LORA_OK && !probeDone) {probeDone=1;Sensor_RadioGpioProbe();}
#endif
    sensorRadioReady=(status==LORA_OK && version==0x12U && (mode&0x87U)==0x81U);
    if(sensorRadioReady) {
        if(powerDiagnostics[4]==8U)powerDiagnostics[4]=0;
        SensorPower_RadioConsumed();DEBUG_PRINT("LoRa Ready\r\n");
    } else {
        sensorRadioRetryDue=SensorTime_NowMs()+5000U;
        DEBUG_PRINT("Error in LoRa connection; retry in 5 seconds\r\n");
    }
    return sensorRadioReady;
}
static int Sensor_RadioSleep(void) {
    if(!sensorRadioReady) {
        /* A spurious DIO edge must not block STOP during the recovery backoff. */
        uint32_t mask=__get_PRIMASK();__disable_irq();
        __HAL_GPIO_EXTI_CLEAR_IT(DIO_Pin);NVIC_ClearPendingIRQ(EXTI0_1_IRQn);
        SensorPower_RadioConsumed();__set_PRIMASK(mask);return 1;
    }
    if(myLoRa.current_mode!=SLEEP_MODE)LoRa_gotoMode(&myLoRa,SLEEP_MODE);
    uint8_t mode=LoRa_read(&myLoRa,RegOpMode);
    if((mode&0x87U)!=0x80U) {
        uint8_t version=LoRa_read(&myLoRa,RegVersion);
        powerDiagnostics[4]=8;sensorRadioReady=0;
        sensorRadioRetryDue=SensorTime_NowMs()+5000U;
        SensorPower_RadioConsumed();
        char message[100];snprintf(message,sizeof(message),
            "LoRa lost configuration: version=0x%02X mode=0x%02X; retry in 5 seconds\r\n",version,mode);
        DEBUG_PRINT(message);return 0;
    }
    /* The response window has ended; do not carry its IRQ into idle STOP. */
    LoRa_write(&myLoRa,RegIrqFlags,0xFF);
    uint32_t mask=__get_PRIMASK();__disable_irq();
    __HAL_GPIO_EXTI_CLEAR_IT(DIO_Pin);NVIC_ClearPendingIRQ(EXTI0_1_IRQn);
    SensorPower_RadioConsumed();__set_PRIMASK(mask);return 1;
}
static HAL_StatusTypeDef Sensor_AccelActive(uint8_t active) {
    uint8_t control;
    if(!sensor_ok)return HAL_ERROR;
    if((active && !sensorAccelSleeping)||(!active && sensorAccelSleeping))return HAL_OK;
    if(KX122_ReadRegister(&hspi2,KX122_CNTL1,&control)!=HAL_OK)return HAL_ERROR;
    uint8_t requested=active?(control|KX122_CNTL1_PC1):(control&~KX122_CNTL1_PC1);
    if(KX122_WriteRegister(&hspi2,KX122_CNTL1,requested)!=HAL_OK)return HAL_ERROR;
    if(KX122_ReadRegister(&hspi2,KX122_CNTL1,&control)!=HAL_OK ||
       !!(control&KX122_CNTL1_PC1)!=!!active)return HAL_ERROR;
    sensorAccelSleeping=!active;
    /* Acquisition startup is waited after the final PC1 transition in
     * KX122_ConfigFIFO_Interrupt(), before clearing startup samples. */
    return HAL_OK;
}
#if defined(BRASENS_SENSOR_POWER_DIAGNOSTIC) && BRASENS_SENSOR_POWER_DIAGNOSTIC
static void Sensor_DiagnosticStates(void) {
    uint8_t who=0xFF,control=0xFF;uint16_t temperatureConfig=0xFFFF;
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef acc=KX122_ReadRegister(&hspi2,KX122_WHO_AM_I,&who);
    if(acc==HAL_OK && who==KX122_WAI_VAL) {
        acc=KX122_ReadRegister(&hspi2,KX122_CNTL1,&control);
        if(acc==HAL_OK && (control&KX122_CNTL1_PC1)) {
            acc=KX122_WriteRegister(&hspi2,KX122_CNTL1,control&~KX122_CNTL1_PC1);
            if(acc==HAL_OK)acc=KX122_ReadRegister(&hspi2,KX122_CNTL1,&control);
        }
    } else acc=HAL_ERROR;
    HAL_IWDG_Refresh(&hiwdg);
    HAL_StatusTypeDef temp=MCP9808_ReadConfig(&hi2c1,&temperatureConfig);
    HAL_IWDG_Refresh(&hiwdg);
    uint8_t radio=LoRa_read(&myLoRa,RegOpMode);
    char message[190];snprintf(message,sizeof(message),
        "Power states: LoRa=0x%02X KXwho=0x%02X CNTL1=0x%02X acc=%u MCPcfg=0x%04X temp=%u DBG=0x%08lX PWR=0x%08lX\r\n",
        radio,who,control,(unsigned)acc,temperatureConfig,(unsigned)temp,
        (unsigned long)DBGMCU->CR,(unsigned long)PWR->CR);
    DEBUG_PRINT(message);HAL_IWDG_Refresh(&hiwdg);
}
#endif
void loop(void) {
#if defined(BRASENS_SENSOR_POWER_DIAGNOSTIC) && BRASENS_SENSOR_POWER_DIAGNOSTIC
    /* Temporary power-isolation image: no acquisition, network or journal writes. */
    if(!Sensor_RadioSleep()) {SensorPower_WaitForInterrupt();return;}
    if(sensor_ok && Sensor_AccelActive(0)!=HAL_OK) {
        powerDiagnostics[4]=9;SensorPower_WaitForInterrupt();return;
    }
    Sensor_DiagnosticStates();
    SensorPower_IdleUntil(SensorTime_NowMs()+10000U,SENSOR_POWER_IDLE);
#else
    Sensor_WorkLoop();
#if BRASENS_SENSOR_LOWPOWER
    uint32_t now=SensorTime_NowMs(),deadline=now+5000U;SensorPowerReason reason=SENSOR_POWER_FAULT;
    int radioAsleep=Sensor_RadioSleep();
    if(sensor_ok && Sensor_AccelActive(0)!=HAL_OK){powerDiagnostics[4]=9;SensorPower_WaitForInterrupt();return;}
    if(!sensorRadioReady) {deadline=sensorRadioRetryDue;reason=SENSOR_POWER_FAULT;}
    else if(sensorJournalReady) {
#if BRASENS_NETWORK_ENABLED
        if(!sensorNetworkLoaded || !sensorNetwork.association.ready) {deadline=now+5000U;reason=SENSOR_POWER_FAULT;}
        else if(!sensorNetwork.verified) {deadline=sensorNetwork.actionDue;reason=SENSOR_POWER_ASSOCIATION;}
        else
#endif
        if(sensorJournal.pending
#if BRASENS_CAPTURE_PROTOCOL_V2
           || SensorV2_NeedsSession(&sensorJournal)
#endif
        ) {deadline=retryWaiting?nextRetryTimestamp+retryDelayMs:now;reason=SENSOR_POWER_RETRY;}
        else if(!sensor_ok){deadline=sensorHardwareRetryDue;reason=SENSOR_POWER_FAULT;}
        else {
            deadline=SensorCaptureSchedule_Deadline(&sensorCaptureSchedule,now);
            reason=sensorCaptureSchedule.wakeRetryPending?SENSOR_POWER_FAULT:SENSOR_POWER_CAPTURE_DUE;
#if BRASENS_NETWORK_ENABLED
            uint32_t survey=sensorNetwork.probeDue;
            uint32_t earliestStay=sensorNetwork.joinedAt+NETWORK_BALANCE_STAY_MS;
            if(SensorDeadline_Remaining(now,survey)<SensorDeadline_Remaining(now,earliestStay))survey=earliestStay;
            deadline=SensorDeadline_Earlier(now,deadline,survey);
#endif
        }
    }
    if(radioAsleep)SensorPower_IdleUntil(deadline,reason);
    else SensorPower_WaitForInterrupt();
#endif
#endif
}
static void Sensor_WorkLoop(void) {
	HAL_IWDG_Refresh(&hiwdg); // Garante que não vai resetar no período ocioso de 1 minuto!
    /* Failed radio startup must recover before touching delivery/association state. */
    if(!sensorRadioReady) {
        if(!SensorDeadline_Remaining(SensorTime_NowMs(),sensorRadioRetryDue))Sensor_RadioInit();
        return;
    }
    HAL_IWDG_Refresh(&hiwdg);
    if (!sensorJournalLoaded) {
        sensorJournalLoaded = 1;
#if BRASENS_CAPTURE_PROTOCOL_V2
        sensorJournalReady=SensorV2_Init(&hi2c1,&sensorJournal);
        /* Refuse a first v2 acquisition over a still-pending legacy waveform. */
        if(sensorJournalReady&&!sensorJournal.session) {
            SensorJournal legacy;int found=FRAM_JournalLoad(&hi2c1,SENSOR_JOURNAL_BASE,SENSOR_JOURNAL_MAGIC,&legacy,sizeof(legacy));
            if(found<0||(found&&legacy.pending)) { sensorJournalReady=0;captureDiagnostics[0]=30;DEBUG_PRINT("Drain pending v1 capture before v2 migration\r\n"); }
        }
#else
        sensorJournalReady = SensorJournal_Init(&hi2c1, &sensorJournal);
#endif
        if (!sensorJournalReady) DEBUG_PRINT("Sensor FRAM journal unavailable; acquisition stopped\r\n");
    }
    if (!sensorJournalReady) return;
#if BRASENS_CAPTURE_PROTOCOL_V2 && BRASENS_SENSOR_ADAPTIVE
    if(!adaptiveLoaded) {
        adaptiveLoaded=1;
        if(!SensorAdaptive_Init(&hi2c1,&adaptiveState,Sensor_AdaptiveUnits())) {
            sensorJournalReady=0;DEBUG_PRINT("Adaptive reference journal unavailable; capture preserved\r\n");return;
        }
    }
#endif
#if BRASENS_NETWORK_ENABLED
    if(!sensorNetworkLoaded) {
        uint8_t uid[12];Network_Uid(uid,HAL_GetUIDw0(),HAL_GetUIDw1(),HAL_GetUIDw2());
        sensorNetworkLoaded=1;
        if(!NetworkSensor_Init(&sensorNetwork,&hi2c1,uid,SensorTime_NowMs())) {
            sensorJournalReady=0;DEBUG_PRINT("Association journal unavailable; acquisition stopped\r\n");return;
        }
    }
    int restartCapture;
    int associated=NetworkSensor_Ensure(&sensorNetwork,&hi2c1,SENSOR_KEY,&sensorNetworkIO,&restartCapture);
    SensorNetwork_Diagnostics();
    if(!associated)return;
    if(restartCapture && sensorJournal.pending) {
#if BRASENS_CAPTURE_PROTOCOL_V2
        sensorJournalReady=SensorV2_Replay(&hi2c1,&sensorJournal);
#else
        sensorJournalReady=SensorJournal_Replay(&hi2c1,&sensorJournal);
#endif
        retryWaiting=0;
        DEBUG_PRINT("Association recovered; pending capture identity preserved, replay from sample 0\r\n");
        if(!sensorJournalReady)return;
    }
#endif
#if BRASENS_CAPTURE_PROTOCOL_V2
    if(SensorV2_Analyzing(&sensorJournal)) {
#if BRASENS_SENSOR_ADAPTIVE
        Sensor_FinishAdaptiveAnalysis();
#endif
        return;
    }
    if(SensorV2_NeedsSession(&sensorJournal)) { Sensor_SendPending();return; }
#endif
    if (sensorJournal.pending) {
        Sensor_SendPending();
        return;
    }
#if BRASENS_NETWORK_ENABLED
    if(NetworkSensor_CheckBalance(&sensorNetwork,&hi2c1,&sensorNetworkIO,0)) {
        SensorNetwork_Diagnostics();return;
    }
#endif

	// Aborta se o hardware não respondeu no setup
	if (sensor_ok == 0) {
		if (!SensorDeadline_Remaining(SensorTime_NowMs(),sensorHardwareRetryDue)) {
			sensorHardwareRetryDue = SensorTime_NowMs()+5000U;
			DEBUG_PRINT("Acelerômetro off. Tentando reconectar...\r\n");
			if (KX122_Init(&hspi2) == HAL_OK)
				sensor_ok = 1;
		}
		return;
	}

	if (SensorCaptureSchedule_Ready(&sensorCaptureSchedule,SensorTime_NowMs())) {
        uint32_t captureStartedMs=SensorTime_NowMs();
#if BRASENS_CAPTURE_PROTOCOL_V2 && BRASENS_SENSOR_ADAPTIVE
        captureRtcUnits=Sensor_AdaptiveUnits();
#endif
        memset((void*)captureDiagnostics,0,sizeof(captureDiagnostics));
        captureDiagnostics[0]=1;captureDiagnostics[6]=captureStartedMs;

		DEBUG_PRINT("\r\n=== INICIANDO CICLO DE 15 MINUTOS ===\r\n");
#if BRASENS_SENSOR_LOWPOWER
        if(!Sensor_RadioSleep() || Sensor_AccelActive(1)!=HAL_OK) {
            SensorCaptureSchedule_WakeResult(&sensorCaptureSchedule,captureStartedMs,SensorTime_NowMs(),0);
            captureDiagnostics[0]=31;DEBUG_PRINT("Acquisition wake-up failed; retry in 5 seconds\r\n");return;
        }
#endif
        SensorCaptureSchedule_WakeResult(&sensorCaptureSchedule,captureStartedMs,SensorTime_NowMs(),1);

		// Prepara a FRAM e inicializa os cálculos de RMS
		/* The previous capture is released logically only after its final ACK. */
		data.rms_accel[0] = 0.0f; data.rms_accel[1] = 0.0f; data.rms_accel[2] = 0.0f;
		data.rms_vel[0] = 0.0f;   data.rms_vel[1] = 0.0f;   data.rms_vel[2] = 0.0f;

		DEBUG_PRINT("Amostrando em 3.2 kHz por polling...\r\n");

		// Configura o FIFO e roteia a interrupção para o pino INT1
		if(KX122_ConfigFIFO_Interrupt(&hspi2)!=HAL_OK) {
            DEBUG_PRINT("FIFO configuration failed; capture not committed\r\n");return;
        }
        captureDiagnostics[0]=2;

		/* Leave FIFO headroom while a batch is stored on the shared I2C bus. */
		#define CHUNK_SIZE 128
		static VibrationRaw chunk_buffer[CHUNK_SIZE];
		uint32_t samples_read = 0;
        uint32_t capturedCrc=0xFFFFFFFFUL;
		uint8_t dummy_release;

		// Variáveis para o cálculo do RMS e Velocidade (Calculado na CPU em background)
#if !BRASENS_CAPTURE_PROTOCOL_V2
		float dt = 0.0003125f; // 1 / 3200 Hz
		static float accel_dc[3] = {0}, vel_integ[3] = {0};
		uint8_t first_sample_flag = 1;
#endif

		// Limpa qualquer flag antiga no sensor antes de iniciar a captura real
		if(KX122_WriteRegister(&hspi2, BUF_CLEAR, 0x80)!=HAL_OK ||
           KX122_ReadRegister(&hspi2, 0x17, &dummy_release)!=HAL_OK) return;
		watermark_flag = 0;

		// ==========================================================
		// CAPTURA DE ALTA FREQUÊNCIA E PROCESSAMENTO
		// ==========================================================
		while (samples_read < SAMPLES) {
			HAL_IWDG_Refresh(&hiwdg); // Evita o reset do Watchdog (440ms)!

			uint16_t chunk_target = MIN(CHUNK_SIZE, SAMPLES - samples_read);

			// Como o pino INT1 e a interrupção WMI podem falhar, vamos fazer 
			// BUF_STATUS reports BYTES. Burst from 0x3B avoids freezing FIFO writes.
			uint16_t fifo_level = 0;
            uint32_t fifoWaitBegan = HAL_GetTick();
			do {
                uint8_t fifo_status[3];
                HAL_StatusTypeDef statusRead=KX122_ReadRegisters(&hspi2,BUF_CNTL2,fifo_status,3);
                captureDiagnostics[1]=(uint32_t)fifo_status[0]|((uint32_t)fifo_status[1]<<8)|((uint32_t)fifo_status[2]<<16);
                captureDiagnostics[4]=statusRead;
                if(statusRead!=HAL_OK ||
                   !Sensor_FifoBytes(fifo_status,&fifo_level) || fifo_level>=KX122_FIFO_MAX_BYTES_16BIT) {
                    captureDiagnostics[0]=20;
                    DEBUG_PRINT("FIFO status error/full: continuity lost; capture not committed\r\n");return;
                }
				HAL_IWDG_Refresh(&hiwdg);
                if (HAL_GetTick() - fifoWaitBegan > 1000) {
                    DEBUG_PRINT("Accelerometer FIFO timeout; capture not committed\r\n");
                    return;
                }
                /* SysTick wakes in <=1 ms; at 3200 Hz this adds <=4 XYZ sets,
                 * well within the FIFO headroom. Keep SPI/TIM2 running here. */
                if(!Sensor_FifoReady(fifo_level,chunk_target))SensorPower_WaitForInterrupt();
            } while (!Sensor_FifoReady(fifo_level,chunk_target));

			// 2. Lê o lote de amostras via SPI (Blocking, pois DMA não está configurado)
            if(KX122_ReadFifoAligned(&hspi2,(uint8_t*)chunk_buffer,chunk_target)!=HAL_OK) {
                captureDiagnostics[0]=21;
                DEBUG_PRINT("FIFO read failed/late: continuity unverified; capture not committed\r\n");return;
            }
            capturedCrc=CaptureV2_CrcUpdate(capturedCrc,chunk_buffer,chunk_target*sizeof(VibrationRaw));

			// 3. Libera o pino INT1 (Latched) no KX122
            if(KX122_ReadRegister(&hspi2,0x17,&dummy_release)!=HAL_OK) return;

			// 4. Grava na FRAM (Blocking, I2C 400kHz limite físico)
			uint32_t mem_address = samples_read * sizeof(VibrationRaw);
            /* Verify the complete original CRC after acquisition. Readback here
             * would double bus occupancy while the sensor's small FIFO fills. */
            uint32_t framBegan=HAL_GetTick();
			if (FRAM_WriteData(&hi2c1, NULL, mem_address, (uint8_t*)chunk_buffer, chunk_target * sizeof(VibrationRaw)) != HAL_OK) {
                DEBUG_PRINT("Capture FRAM write/readback failed; capture will be retried\r\n");
                return;
            }
            uint32_t framDuration=HAL_GetTick()-framBegan;
            if(framDuration>captureDiagnostics[5]) captureDiagnostics[5]=framDuration;


			samples_read += chunk_target;
            captureDiagnostics[2]=samples_read;captureDiagnostics[7]=HAL_GetTick();
		}

#if BRASENS_SENSOR_LOWPOWER
        /* All XYZ samples are already stored; stop the ADC before sealing,
         * temperature conversion and delivery. Preserve data if standby fails. */
        if(Sensor_AccelActive(0)!=HAL_OK)DEBUG_PRINT("Accelerometer standby failed after capture\r\n");
#endif



		//snprintf(msg_buf, sizeof(msg_buf), "RMS Accel: %.2f, %.2f, %.2f\r\nRMS Vel: %.4f, %.4f, %.4f\r\n",
		//		 data.rms_accel[0], data.rms_accel[1], data.rms_accel[2],
		//		 data.rms_vel[0], data.rms_vel[1], data.rms_vel[2]);
		//DEBUG_PRINT(msg_buf);

        captureDiagnostics[0]=3;
		DEBUG_PRINT("Captura concluída. Exportando dados brutos da FRAM...\r\n");

		// ==========================================================
		// EXPORTAÇÃO DOS DADOS VIA LORA (Máquina de Estados + ACK)
		// ==========================================================
#if BRASENS_CAPTURE_PROTOCOL_V2
        SensorV2_SealCapture(capturedCrc^0xFFFFFFFFUL);
#else
        /* Seal each raw range before committing the capture journal. */
        VibrationRaw verify[TRANSMISSION_DATA_PACKAGE];
        uint32_t storedCrc=0xFFFFFFFFUL;
        for (uint32_t i = 0; i < SENSOR_PACKET_COUNT; ++i) {
            HAL_IWDG_Refresh(&hiwdg);
            uint32_t first = i * TRANSMISSION_DATA_PACKAGE;
            uint32_t count = SAMPLES - first;
            if (count > TRANSMISSION_DATA_PACKAGE) count = TRANSMISSION_DATA_PACKAGE;
            if (FRAM_ReadData(&hi2c1, first * sizeof(VibrationRaw), (uint8_t *)verify, count * sizeof(VibrationRaw)) != HAL_OK) return;
            storedCrc=CaptureV2_CrcUpdate(storedCrc,verify,count*sizeof(VibrationRaw));
			// Legacy diagnostic RMS is calculated only after the capture is complete.
			for (int i = 0; i < count; i++) {
				float a[3];
				a[0] = (float)verify[i].x / _g_sens;
				a[1] = (float)verify[i].y / _g_sens;
				a[2] = (float)verify[i].z / _g_sens;

				if (first_sample_flag) {
					accel_dc[0] = a[0]; accel_dc[1] = a[1]; accel_dc[2] = a[2];
					vel_integ[0] = 0.0f; vel_integ[1] = 0.0f; vel_integ[2] = 0.0f;
					first_sample_flag = 0;
				}

				data.rms_accel[0] += (a[0] * a[0]);
				data.rms_accel[1] += (a[1] * a[1]);
				data.rms_accel[2] += (a[2] * a[2]);

				for (int j = 0; j < 3; j++) {
					accel_dc[j] = DC_ALPHA * accel_dc[j] + (1.0f - DC_ALPHA) * a[j];
					float a_ac = (a[j] - accel_dc[j]) * GRAVITY_MS2;
					vel_integ[j] = vel_integ[j] * VEL_LEAK + a_ac * dt;
					data.rms_vel[j] += vel_integ[j] * vel_integ[j];
				}
			}

            uint32_t crc = FRAM_Crc32(verify, count * sizeof(VibrationRaw));
            if (FRAM_WriteVerified(&hi2c1, SENSOR_CRC_BASE + i * sizeof(crc), &crc, sizeof(crc)) != HAL_OK) return;
        }
        if(storedCrc!=capturedCrc) { captureDiagnostics[0]=22;DEBUG_PRINT("Captured/stored CRC mismatch; capture not committed\r\n");return; }
		// Finaliza a raiz quadrada das fórmulas de RMS
		data.rms_accel[0] = sqrt(data.rms_accel[0] / SAMPLES);
		data.rms_accel[1] = sqrt(data.rms_accel[1] / SAMPLES);
		data.rms_accel[2] = sqrt(data.rms_accel[2] / SAMPLES);

		data.rms_vel[0] = sqrt((data.rms_vel[0] * 1000.0f) / SAMPLES);
		data.rms_vel[1] = sqrt((data.rms_vel[1] * 1000.0f) / SAMPLES);
		data.rms_vel[2] = sqrt((data.rms_vel[2] * 1000.0f) / SAMPLES);


		// Envia o DataPackage (Resumo RMS e status)
		Transmission_Data data_pkg = {0};
        ++sensorJournal.acquisitionSequence;
        data_pkg.acquisitionTag = (uint8_t)(sensorJournal.acquisitionSequence % 255U + 1U);
		data_pkg.type = 'D';
		strncpy(data_pkg.key, SENSOR_KEY, sizeof(data_pkg.key));
		memcpy(data_pkg.rms_accel, data.rms_accel, sizeof(float)*3);
		memcpy(data_pkg.rms_vel, data.rms_vel, sizeof(float)*3);
		
		double temp = 0;
        if(readTemperature(&hi2c1,&temp)!=HAL_OK) {
            captureDiagnostics[0]=23;
            DEBUG_PRINT("Temperature unavailable: legacy summary not committed\r\n");return;
        }
		data_pkg.temperature = (float)temp;
        HAL_IWDG_Refresh(&hiwdg);
        if(MAX17048_ReadSOCPercent(&hi2c1,&data_pkg.battery)!=HAL_OK) {
            /* Compatible v1 absence marker; ingestion converts to JSON/DB null.
             * V2 uses an explicit availability flag instead. */
            data_pkg.battery=-1.0f;
            DEBUG_PRINT("Battery SOC unavailable: sending v1 unknown marker\r\n");
        }
		data_pkg.sample_rate = 3200;
		data_pkg.total_samples = SAMPLES;
		data_pkg.sensitivity = _g_sens;

        if (!Delivery_Valid(&data_pkg, sizeof(data_pkg))) {
            DEBUG_PRINT("Invalid acquisition metadata; capture not committed\r\n");
            return;
        }
        sensorJournal.summary = data_pkg;
        sensorJournal.nextPacket = 0;
        sensorJournal.pending = 1;
        if (!SensorJournal_Save(&hi2c1, &sensorJournal)) {
            sensorJournalReady = 0;
            DEBUG_PRINT("Cannot commit acquisition journal; preserved for restart\r\n");
            return;
        }
        DEBUG_PRINT("Capture committed. Sending pending packets with durable ACKs.\r\n");
        captureDiagnostics[0]=4;
#endif

	}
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
	NVIC_SystemReset();
	while (1) {
	}
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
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
