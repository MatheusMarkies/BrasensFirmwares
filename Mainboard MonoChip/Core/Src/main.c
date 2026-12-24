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
#include <stdlib.h>
#include "LoRa.h"
#include "FRAM.h"
#include "BrasensFirmware.h"
#include "FramQueue.h"
#include "HttpDelivery.h"
#include "HttpDeliveryV2.h"
#include "ServerReplyV2.h"
#include "MainboardHealth.h"
#include "NetworkGateway.h"
#include "NetworkHttp.h"
#ifndef BRASENS_NETWORK_ENABLED
#define BRASENS_NETWORK_ENABLED 1
#endif
#include <cJSON.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
typedef struct {
	uint8_t rxBuffer[255];
	char type;
} LoRa_Data;

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

IWDG_HandleTypeDef hiwdg;

SPI_HandleTypeDef hspi1;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_SPI1_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_IWDG_Init(void);
/* USER CODE BEGIN PFP */
#define COM_PRINT(msg) HAL_UART_Transmit(&huart2, (uint8_t*)msg, strlen(msg), 200)
void SENDING_ACK(const void *packet, uint16_t length);
static int Gateway_UploadNext(void);
static int Gateway_SendHeartbeat(void);
static void Gateway_Identity(void);
static void Gateway_ServiceDelay(uint32_t duration);
void Process_LoRa_Ring(void);

void setup(void);
void loop(void);
void BlinkLed(void);
void sendReady(void);
void GSM_RX_Callback(void);
void GSM_TX_Callback(void);
void MSP_RX_Callback(void);
void MSP_TX_Callback(void);
cJSON* transmission_data_to_json(const Transmission_Data *data);
cJSON* transmission_vibrationpackage_to_json(
		const Transmission_VibrationPackage *vibrationPackage);
uint16_t GSM_Send_HTTP_POST(char *json);
uint8_t sendATWithTimeOut(char command[], char answer[], uint32_t timeout_ms);
void GSM_PDP_Context_Activate(char *apn, char *user, char *pwd);
uint8_t GSM_Disconnect_TCP(void);

#define DEBUG_PRINT(msg) HAL_UART_Transmit(&huart1, (uint8_t*)(msg), strlen(msg), 100)

LoRa myLoRa;

// LORA_DATA_BUFFER_SIZE transient buffer removido para salvar 1KB de RAM
uint8_t packet_size = 0;
uint8_t lora_recived_package = 0;

volatile uint32_t last_lora_receive_timestamp = 0;

/* ISR only marks work; SPI transactions run in the foreground. */
volatile uint8_t lora_irq_pending = 0;

Transmission_Data data;
Transmission_VibrationPackage vibrationPackage;
FRAM_Metadata metadata;

char apn[] = "timbrasil.br";
char user[] = "tim";
char pwd[] = "tim";

/* BEHAVIOR */
static FramQueue gatewayQueue;
static int Gateway_NetworkSend(const uint8_t *frame,uint16_t length,void *context);
#if BRASENS_NETWORK_ENABLED
static NetworkGateway gatewayNetwork;
#endif
static char mainboardKey[MAINBOARD_KEY_SIZE];
static uint32_t lastHealthProofTick, lastHeartbeatAttemptTick;
static uint8_t mainboardHasProof, heartbeatAttempted;
typedef enum {
	FREE_STATUS = 0, RECEIVING = 1
} MSPStatus;

/* The inactive UART bridge retains only bounded RD/NX/OK control input. */
uint8_t MSP_RX_Buffer[32];
uint8_t MSP_RX_Stream_Data = 0;
int MSP_Stream_Index = 0;
uint32_t lastMSPRxTick = 0;
MSPStatus mspStatus = FREE_STATUS;

const uint32_t MSP_TIMEOUT = 10 * 1000;
const uint32_t GSM_TIMEOUT = 15 * 1000;
const uint32_t LED_BLINK_DURATION_MS = 150;
static uint32_t uploadRetryDelayMs = 100;
const uint32_t READ_SERIAL_INTERVAL_MS = 20;
const uint32_t SEND_AT_INTERVAL_MS = 50;

volatile uint32_t last_read_serial_timestamp = 0;
volatile uint32_t last_send_at_timestamp = 0;

volatile int led_is_on = 0;
volatile uint32_t led_on_timestamp = 0;

uint32_t last_send_attempt_timestamp = 0;
/* BEHAVIOR */

/* GSM */
typedef enum {
	//STARTING
	FREE = 0,
	WAITING = 1,
	RX = 2,
	PROCESSING = 3,
} GSMStatus;

uint8_t GSM_RX_Buffer[500];
uint8_t GSM_RX_Stream_Data = 0;
volatile int GSM_Stream_Index = 0;
static volatile uint8_t gsmRxOverflow;
static uint8_t gatewayServerReply[CAPTURE_V2_C_SIZE];
static uint16_t gatewayServerReplyLength;

uint32_t lastRxTick = 0;

volatile GSMStatus gsmStatus = FREE;
/* GSM */

int started = 0;

const char server[] = "ec2-35-88-115-76.us-west-2.compute.amazonaws.com";
const uint16_t port = 8080;
const char resource[] = "/data/register";

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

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
  MX_SPI1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_IWDG_Init();
  /* USER CODE BEGIN 2 */
	setup();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
		loop();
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLLMUL_4;
  RCC_OscInitStruct.PLL.PLLDIV = RCC_PLLDIV_2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_USART1|RCC_PERIPHCLK_USART2
                              |RCC_PERIPHCLK_I2C1;
  PeriphClkInit.Usart1ClockSelection = RCC_USART1CLKSOURCE_SYSCLK;
  PeriphClkInit.Usart2ClockSelection = RCC_USART2CLKSOURCE_SYSCLK;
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
  hi2c1.Init.Timing = 0x00100413;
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
	  hiwdg.Init.Prescaler = IWDG_PRESCALER_256;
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
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  huart2.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  HAL_GPIO_WritePin(NSS_GPIO_Port, NSS_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LORA_RST_GPIO_Port, LORA_RST_Pin, GPIO_PIN_SET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOB, K_Pin|DEBUG_LED_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : DIO_Pin */
  GPIO_InitStruct.Pin = DIO_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(DIO_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : NSS_Pin */
  GPIO_InitStruct.Pin = NSS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(NSS_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : LORA_RST_Pin K_Pin DEBUG_LED_Pin */
  GPIO_InitStruct.Pin = LORA_RST_Pin|K_Pin|DEBUG_LED_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI0_1_IRQn, 0, 0);
  HAL_NVIC_EnableIRQ(EXTI0_1_IRQn);

  /* USER CODE BEGIN MX_GPIO_Init_2 */
  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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

void INIT_GSM_K() {
	HAL_GPIO_WritePin(K_GPIO_Port, K_Pin, GPIO_PIN_RESET);
	Gateway_ServiceDelay(100);
	HAL_GPIO_WritePin(K_GPIO_Port, K_Pin, GPIO_PIN_SET);
	Gateway_ServiceDelay(1000);
	HAL_GPIO_WritePin(K_GPIO_Port, K_Pin, GPIO_PIN_RESET);
}

void setup() {
	DEBUG_PRINT("Starting...\r\n");

	// SX1276 compatible module connected to SPI1, NSS pin connected to GPIO with label LORA_NSS
	myLoRa = newLoRa();

	myLoRa.CS_port = NSS_GPIO_Port;
	myLoRa.CS_pin = NSS_Pin;
	myLoRa.reset_port = LORA_RST_GPIO_Port;
	myLoRa.reset_pin = LORA_RST_Pin;
	myLoRa.DIO0_port = DIO_GPIO_Port;
	myLoRa.DIO0_pin = DIO_Pin;
	myLoRa.hSPIx = &hspi1;

	myLoRa.frequency = 915;
	myLoRa.spredingFactor = SF_7;
	myLoRa.bandWidth = BW_125KHz;
	myLoRa.crcRate = CR_4_5;
	myLoRa.power = POWER_14db;
	myLoRa.overCurrentProtection = 100;
	myLoRa.preamble = 8;

	if (LoRa_init(&myLoRa) == LORA_OK) {
		DEBUG_PRINT("LoRa Ready\r\n");
	} else
		DEBUG_PRINT("Error in LoRa connection\r\n");

	if (FRAM_Init(&hi2c1) != HAL_ERROR)
		DEBUG_PRINT("FRAM Ready\r\n");
	else
		DEBUG_PRINT("Error in FRAM connection\r\n");

	LoRa_startReceiving(&myLoRa);

	if (!FramQueue_Init(&gatewayQueue, &hi2c1)) {
        DEBUG_PRINT("FRAM queue recovery failed: queue unavailable, ACK disabled\r\n");
    } else {
        char message[80];
        snprintf(message, sizeof(message), "FRAM queue recovered at startup: %lu pending packets\r\n", (unsigned long)gatewayQueue.state.count);
        DEBUG_PRINT(message);
    }
	Gateway_Identity();
#if BRASENS_NETWORK_ENABLED
    uint8_t radioUid[12];Network_Uid(radioUid,HAL_GetUIDw0(),HAL_GetUIDw1(),HAL_GetUIDw2());
    NetworkGateway_Init(&gatewayNetwork,radioUid);
#endif
    started=1; /* Association remains local while the modem is being initialized. */

	HAL_GPIO_WritePin(DEBUG_LED_GPIO_Port, DEBUG_LED_Pin, GPIO_PIN_SET);
	I2C_Scan();

	INIT_GSM_K();



	//sendAT("AT+CRESET\r\n", "OK");
	//sendAT("AT+HTTPTERM\r\n", "OK");
	Gateway_ServiceDelay(2000);

	//sendAT("AT+CMEE=2\r\n", "OK");
	GSM_PDP_Context_Activate(apn, user, pwd);

	Gateway_ServiceDelay(2000);
	HAL_GPIO_WritePin(DEBUG_LED_GPIO_Port, DEBUG_LED_Pin, GPIO_PIN_RESET);

	started = 1;
	DEBUG_PRINT("Started!\r\n");
}

void send_NACK(char *sensor_key) {

}

void format_LoRa_Data_buffer() {
	DEBUG_PRINT("Buffer de data formatado.\r\n");
}

// Funções removidas


/* Durable handoff: ACK is sent only after record + journal were verified. */
#if !BRASENS_NETWORK_ENABLED
static struct { uint8_t key[6], tag; } gatewaySessions[8];
static uint8_t gatewaySessionNext;
static CaptureV2Identity gatewaySessionsV2[8];
static uint8_t gatewaySessionV2Next;
static int Gateway_KnowsAcquisition(const uint8_t *packet) {
    if(packet[1]==2) {
        CaptureV2Identity id;CaptureV2_ReadIdentity(packet,16,&id);
        for(unsigned i=0;i<8;++i) if(id.session==gatewaySessionsV2[i].session&&id.sequence==gatewaySessionsV2[i].sequence&&!memcmp(id.key,gatewaySessionsV2[i].key,6)) return 1;
        return 0;
    }
    for (unsigned i = 0; i < 8; ++i)
        if (gatewaySessions[i].tag == packet[7] && !memcmp(gatewaySessions[i].key, packet + 1, 6)) return 1;
    return 0;
}
static void Gateway_RememberAcquisition(const uint8_t *packet) {
    if(packet[1]==2) {
        CaptureV2Identity id;CaptureV2_ReadIdentity(packet,16,&id);unsigned slot=gatewaySessionV2Next;
        for(unsigned i=0;i<8;++i) if(!gatewaySessionsV2[i].session||!memcmp(id.key,gatewaySessionsV2[i].key,6)) { slot=i;break; }
        gatewaySessionsV2[slot]=id;gatewaySessionV2Next=(slot+1)%8;return;
    }
    unsigned slot = gatewaySessionNext;
    for (unsigned i = 0; i < 8; ++i) {
        if (!gatewaySessions[i].tag || !memcmp(gatewaySessions[i].key, packet + 1, 6)) { slot = i; break; }
    }
    memcpy(gatewaySessions[slot].key, packet + 1, 6);
    gatewaySessions[slot].tag = packet[7]; gatewaySessionNext = (slot + 1) % 8;
}
static void Gateway_ForgetAcquisition(const uint8_t *packet) {
    CaptureV2Identity id;CaptureV2_ReadIdentity(packet,16,&id);
    for(unsigned i=0;i<8;++i) if(id.session==gatewaySessionsV2[i].session&&id.sequence==gatewaySessionsV2[i].sequence&&!memcmp(id.key,gatewaySessionsV2[i].key,6)) memset(&gatewaySessionsV2[i],0,sizeof(id));
}
static void Gateway_SendReplay(const uint8_t *packet,uint16_t length) {
    uint8_t reply[8];DeliveryFrame_Receipt(reply,packet,length,'R');
    HAL_IWDG_Refresh(&hiwdg);uint8_t sent=LoRa_transmit(&myLoRa,reply,sizeof(reply),200);LoRa_startReceiving(&myLoRa);
    DEBUG_PRINT(sent ? "LoRa replay requested: acquisition start missing, resend from sample 0\r\n" : "LoRa replay request timeout; no ACK\r\n");
}
static int processing_data_in_FRAM(const LoRa_Data *received) {
    uint16_t length = DeliveryFrame_Length(received->rxBuffer,sizeof(received->rxBuffer));
    uint32_t previousCount = gatewayQueue.state.count;
    if (gatewayQueue.ready && DeliveryFrame_Valid(received->rxBuffer, length) && received->type!='S' && received->type!='M' && !Gateway_KnowsAcquisition(received->rxBuffer)) {
        uint16_t start = 0;
        if (received->type == 'V') memcpy(&start, received->rxBuffer + (received->rxBuffer[1]==2 ? 18 : 8), sizeof(start));
        if (received->type != 'V' || start != 0) {
            Gateway_SendReplay(received->rxBuffer,length);
            return 0;
        }
    }
    if (!FramQueue_Push(&gatewayQueue, &hi2c1, received->rxBuffer, length)) {
        DEBUG_PRINT("LoRa packet retained by sensor: invalid, full queue or FRAM error\r\n");
        return 0;
    }
    if(received->type!='S'&&received->type!='M') Gateway_RememberAcquisition(received->rxBuffer);
    SENDING_ACK(received->rxBuffer, length);
    char message[112];
    snprintf(message, sizeof(message), "FRAM %s: type=%c key=%.5s tag=%u, %lu queued\r\n",
        gatewayQueue.state.count == previousCount ? "duplicate confirmed" : "saved and verified",
        received->type, (const char *)received->rxBuffer + (received->rxBuffer[1]==2 ? 2 : 1), received->rxBuffer[7],
        (unsigned long)gatewayQueue.state.count);
    DEBUG_PRINT(message);
    return 1;
}
#endif
static int Gateway_NetworkSend(const uint8_t *frame,uint16_t length,void *context) {
    (void)context;HAL_IWDG_Refresh(&hiwdg);
    int sent=LoRa_transmit(&myLoRa,(uint8_t *)frame,(uint8_t)length,500);
    LoRa_startReceiving(&myLoRa);return sent;
}
void Process_LoRa_Ring(void) {
    if(!started)return;
    if(!lora_irq_pending) {
#if BRASENS_NETWORK_ENABLED
        NetworkGateway_Poll(&gatewayNetwork,&gatewayQueue,HAL_GetTick(),Gateway_NetworkSend,NULL);
#endif
        return;
    }
    lora_irq_pending = 0;
    LoRa_Data received = {0};
    uint8_t size = LoRa_receive(&myLoRa, received.rxBuffer, sizeof(received.rxBuffer));
    received.type = received.rxBuffer[0];
    if (!size) return;
    char message[64];
    snprintf(message, sizeof(message), "LoRa RX: type=0x%02X bytes=%u\r\n", received.type, size);
    DEBUG_PRINT(message);
#if BRASENS_NETWORK_ENABLED
    /* Unaddressed legacy radio frames cannot safely be ACKed by several boards.
       Already durable legacy records can still drain through the uploader. */
    if(NetworkGateway_Handle(&gatewayNetwork,&gatewayQueue,&hi2c1,received.rxBuffer,size,
            HAL_GetTick(),Gateway_NetworkSend,NULL)) {
        last_lora_receive_timestamp=HAL_GetTick();BlinkLed();
    }
#else
    if (!DeliveryFrame_Valid(received.rxBuffer,size)) {
        DEBUG_PRINT("LoRa rejected: unexpected type or length, no ACK\r\n");
        return;
    }
    last_lora_receive_timestamp = HAL_GetTick();
    HAL_IWDG_Refresh(&hiwdg);
    BlinkLed();
    processing_data_in_FRAM(&received);
#endif
}
static void Gateway_ServiceDelay(uint32_t duration) {
    uint32_t began=HAL_GetTick();
    while((uint32_t)(HAL_GetTick()-began)<duration){HAL_IWDG_Refresh(&hiwdg);Process_LoRa_Ring();}
}
void loop(void) {
    HAL_IWDG_Refresh(&hiwdg);
    if (led_is_on && HAL_GetTick() - led_on_timestamp >= LED_BLINK_DURATION_MS) {
        HAL_GPIO_WritePin(DEBUG_LED_GPIO_Port, DEBUG_LED_Pin, GPIO_PIN_RESET);
        led_is_on = 0;
    }
    Process_LoRa_Ring();
    /* The foreground loop serializes HTTP commands. RX describes received UART
       data, not modem ownership; unsolicited responses must not stall delivery. */
    if (gatewayQueue.ready && gatewayQueue.state.count &&
        HAL_GetTick() - last_send_attempt_timestamp >= uploadRetryDelayMs) {
        uploadRetryDelayMs = Gateway_UploadNext() ? 100 : 5000;
        last_send_attempt_timestamp = HAL_GetTick();
    }
    if (gatewayQueue.ready && MainboardHealth_Due(HAL_GetTick(),lastHealthProofTick,
            lastHeartbeatAttemptTick,mainboardHasProof,heartbeatAttempted,gatewayQueue.state.count))
        Gateway_SendHeartbeat();
}
/* Keep the frame outside the stack while AT waits service incoming LoRa. */
static FramQueueRecord uploadRecord;
static uint8_t uploadNetworkContext[NETWORK_HEADER_SIZE];
static char jsonVPBuffer[1700];
static void Gateway_Identity(void) {
    if(!mainboardKey[0]) {
        uint8_t uid[12];Network_Uid(uid,HAL_GetUIDw0(),HAL_GetUIDw1(),HAL_GetUIDw2());
        Network_CompactUid(mainboardKey,uid);
    }
}
static void Gateway_RecordHealthProof(uint16_t status) {
    if(status==200 || status==201 || status==406) {
        lastHealthProofTick=HAL_GetTick();mainboardHasProof=1;
    }
}
static int Gateway_SendHeartbeat(void) {
    Gateway_Identity();
    heartbeatAttempted=1;lastHeartbeatAttemptTick=HAL_GetTick();
    // Static buffer is shared safely: HTTP commands run only in the foreground.
    int length=snprintf(jsonVPBuffer,sizeof(jsonVPBuffer),"{\"type\":\"H\",\"mainboardKey\":\"%s\"}",mainboardKey);
    if(length<=0 || (size_t)length>=sizeof(jsonVPBuffer)) return 0;
    gatewayServerReplyLength=0;
    uint16_t status=GSM_Send_HTTP_POST(jsonVPBuffer);
    // H returns 200, so it can never be interpreted as an S/D commit receipt.
    if(status==200) {Gateway_RecordHealthProof(status);return 1;}
    return 0;
}
static int Gateway_UploadNext(void) {
    if (!FramQueue_Peek(&gatewayQueue, &hi2c1, &uploadRecord)) {
        DEBUG_PRINT("FRAM head failed CRC/read validation; retained for diagnosis\r\n");
        return 0;
    }
    uint8_t addressed=uploadRecord.bytes[0]==NETWORK_MAGIC;
    uint8_t joined=addressed && uploadRecord.bytes[2]==NETWORK_JOIN;
    uint32_t records=1;uint16_t length=0;
    if(addressed) {
        uint8_t ownUid[12];Network_Uid(ownUid,HAL_GetUIDw0(),HAL_GetUIDw1(),HAL_GetUIDw2());
        if(memcmp(uploadRecord.bytes+6,ownUid,12))return 0;
        memcpy(uploadNetworkContext,uploadRecord.bytes,NETWORK_HEADER_SIZE);
        if(joined) {
            if(!NetworkHttp_Join(uploadRecord.bytes,FramQueue_FrameLength(uploadRecord.bytes,sizeof(uploadRecord.bytes)),jsonVPBuffer,sizeof(jsonVPBuffer)))return 0;
        } else {
            uint16_t firstLength=FramQueue_FrameLength(uploadRecord.bytes,sizeof(uploadRecord.bytes));
            if(uploadRecord.bytes[4]==2) {
                FramQueueRecord second;
                if(!FramQueue_PeekAt(&gatewayQueue,&hi2c1,1,&second))return 0;
                memcpy(uploadNetworkContext,second.bytes,NETWORK_HEADER_SIZE);
                length=Network_Assemble(uploadRecord.bytes,firstLength,second.bytes,
                    FramQueue_FrameLength(second.bytes,sizeof(second.bytes)),uploadRecord.bytes);records=2;
            } else length=Network_Assemble(uploadRecord.bytes,firstLength,NULL,0,uploadRecord.bytes);
            if(!length)return 0;
        }
    } else length=DeliveryFrame_Length(uploadRecord.bytes,sizeof(uploadRecord.bytes));
    uint8_t v2=!joined && uploadRecord.bytes[1]==2;
    if (!joined && !(v2 ? CaptureV2_Json(uploadRecord.bytes,length,jsonVPBuffer,sizeof(jsonVPBuffer)) : Delivery_Json(uploadRecord.bytes,length,jsonVPBuffer,sizeof(jsonVPBuffer)))) {
        DEBUG_PRINT("JSON rejected or too large; queue retained\r\n");
        return 0;
    }
    Gateway_Identity();
    if(!joined && !MainboardHealth_Envelope(jsonVPBuffer,sizeof(jsonVPBuffer),mainboardKey)) return 0;
    if(addressed && !joined && !NetworkHttp_Metadata(jsonVPBuffer,sizeof(jsonVPBuffer),uploadNetworkContext))return 0;
    char message[96];
    snprintf(message, sizeof(message), "HTTP POST: type=%c key=%.5s, %lu queued\r\n",
        joined?'G':uploadRecord.bytes[0], (const char *)uploadRecord.bytes + (joined?40:(v2 ? 2 : 1)), (unsigned long)gatewayQueue.state.count);
    DEBUG_PRINT(message);
    gatewayServerReplyLength=0;
    uint16_t status = GSM_Send_HTTP_POST(jsonVPBuffer);
    Gateway_RecordHealthProof(status);
    if(v2 && uploadRecord.bytes[0]=='D' && status==406) {
        /* This head is recoverable by full replay. Retain custody at the sensor,
           release the incomplete summary so replay packets can drain. */
        if(!FramQueue_ReplayHead(&gatewayQueue,&hi2c1)) return 0;
        if(addressed) {
#if BRASENS_NETWORK_ENABLED
            NetworkGateway_Forget(&gatewayNetwork,uploadNetworkContext,uploadRecord.bytes);
#endif
            uint8_t ack[8],reply[52];DeliveryFrame_Receipt(ack,uploadRecord.bytes,length,'R');
            uint16_t bytes=Network_Reply(reply,sizeof(reply),uploadNetworkContext,NETWORK_RECEIPT,ack,8);
            Gateway_NetworkSend(reply,bytes,NULL);
        }
#if !BRASENS_NETWORK_ENABLED
        else {Gateway_ForgetAcquisition(uploadRecord.bytes);Gateway_SendReplay(uploadRecord.bytes,length);}
#endif
        DEBUG_PRINT("HTTP 406: capture incomplete; sensor replay required, no remote commit\r\n");return 1;
    }
    if(v2 && (uploadRecord.bytes[0]=='S'||uploadRecord.bytes[0]=='D'||uploadRecord.bytes[0]=='M') &&
       (status!=201 || gatewayServerReplyLength!=(uploadRecord.bytes[0]=='S' ? 20 : 24))) {
        DEBUG_PRINT("HTTP v2 receipt missing or invalid: packet retained, no P/C/K\r\n");return 0;
    }
    if(joined && status!=200)return 0;
    if (Delivery_HttpCommitted(status)) {
        if (FramQueue_RemoveMany(&gatewayQueue, &hi2c1, records, !(v2 && uploadRecord.bytes[0]!='V'))) {
            if(gatewayServerReplyLength) {
                if(addressed) {
                    uint8_t reply[68];uint16_t bytes=Network_Reply(reply,sizeof(reply),uploadNetworkContext,
                        NETWORK_RECEIPT,gatewayServerReply,(uint8_t)gatewayServerReplyLength);
                    Gateway_NetworkSend(reply,bytes,NULL);
                }
#if !BRASENS_NETWORK_ENABLED
                else Gateway_NetworkSend(gatewayServerReply,gatewayServerReplyLength,NULL);
#endif
            }
            snprintf(message, sizeof(message), "HTTP %u: confirmed, %lu packets remain in FRAM\r\n", status, (unsigned long)gatewayQueue.state.count);
            DEBUG_PRINT(message);
            return 1;
        }
        DEBUG_PRINT("HTTP committed but queue journal failed; restart to recover\r\n");
    } else {
        snprintf(message, sizeof(message), "HTTP %u: packet remains in FRAM (%lu queued)\r\n", status, (unsigned long)gatewayQueue.state.count);
        DEBUG_PRINT(message);
    }
    return 0;
}

//Mainboard Serial Protocol
void MSP_RX_Callback() {
	if (MSP_Stream_Index < (int) sizeof(MSP_RX_Buffer) - 1)
		MSP_RX_Buffer[MSP_Stream_Index++] = MSP_RX_Stream_Data;
	lastMSPRxTick = HAL_GetTick();
	mspStatus = RECEIVING;
	HAL_UART_Receive_IT(&huart1, &MSP_RX_Stream_Data, 1);
}

void MSP_TX_Callback() {

}

void resetMSPBuffers() {
	MSP_RX_Stream_Data = 0;
	MSP_Stream_Index = 0;
	memset(MSP_RX_Buffer, 0, sizeof(MSP_RX_Buffer));
}

/* The inactive legacy UART protocol cannot dequeue durable HTTP records. */
void READ_MSP_Serial_Commands(void) { }

void sendReady() {
	char *cmd = "RD";
	uint8_t commandBuffer[20] = { 0 };
	memcpy(commandBuffer, (uint8_t*) cmd, strlen(cmd) + 1);
	HAL_UART_Transmit_IT(&huart1, commandBuffer, sizeof(commandBuffer));
}

/* HANDLE BEHAVIOR */

/* HANDLE JSON */

char* float_to_two_char_string(float value) {
	static char buffer[10];
	snprintf(buffer, sizeof(buffer), "%.3f", value);
	return buffer;
}

cJSON* transmission_data_to_json(const Transmission_Data *data) {
	cJSON *json = cJSON_CreateObject();
	char temp_float_buffer_rms_accel[10];
	char temp_float_buffer_rms_vel[10];

	if (json != NULL) {
		cJSON_AddStringToObject(json, "type", "D");
		cJSON_AddStringToObject(json, "key", data->key);

		cJSON *rms_accel = cJSON_CreateArray();
		for (int i = 0; i < 3; i++) {
			snprintf(temp_float_buffer_rms_accel,
					sizeof(temp_float_buffer_rms_accel), "%.4f",
					data->rms_accel[i]);
			cJSON_AddItemToArray(rms_accel,
					cJSON_CreateString(temp_float_buffer_rms_accel));
		}
		cJSON_AddItemToObject(json, "rms_accel", rms_accel);

		cJSON *rms_vel = cJSON_CreateArray();
		for (int i = 0; i < 3; i++) {
			snprintf(temp_float_buffer_rms_vel,
					sizeof(temp_float_buffer_rms_vel), "%.4f",
					data->rms_vel[i]);
			cJSON_AddItemToArray(rms_vel,
					cJSON_CreateString(temp_float_buffer_rms_vel));
		}
		cJSON_AddItemToObject(json, "rms_vel", rms_vel);

		cJSON_AddNumberToObject(json, "temperature", data->temperature);
		cJSON_AddNumberToObject(json, "battery", data->battery);
	}

	return json;
}

cJSON* transmission_vibrationpackage_to_json(
		const Transmission_VibrationPackage *data) {
	cJSON *json = cJSON_CreateObject();

	if (json != NULL) {
		cJSON_AddStringToObject(json, "type", "V");
		cJSON_AddStringToObject(json, "key", data->key);

		cJSON *dataPackage = cJSON_CreateArray();
		for (int i = 0; i < TRANSMISSION_DATA_PACKAGE; i++) {
			cJSON *vib_obj = cJSON_CreateObject();
			cJSON_AddNumberToObject(vib_obj, "x", data->dataPackage[i].x);
			cJSON_AddNumberToObject(vib_obj, "y", data->dataPackage[i].y);
			cJSON_AddNumberToObject(vib_obj, "z", data->dataPackage[i].z);
			cJSON_AddItemToArray(dataPackage, vib_obj);
		}
		cJSON_AddItemToObject(json, "dataPackage", dataPackage);

		cJSON_AddNumberToObject(json, "start", data->start);
		cJSON_AddNumberToObject(json, "end", data->end);
	}

	return json;
}

char* generateTransmissionDataJSON(Transmission_Data *data) {
	char *json = (char*) malloc(384 * sizeof(char));

	snprintf(json, 384,
			"{\"type\":\"%c\",\"key\":\"%s\",\"rmsAccel\":[%.3f,%.3f,%.3f],\"rmsVel\":[%.3f,%.3f,%.3f],\"temperature\":%.3f,\"battery\":%.3f,\"sampleRate\":%d,\"totalSamples\":%d,\"sensitivity\":%.1f}",
			data->type, data->key, data->rms_accel[0], data->rms_accel[1],
			data->rms_accel[2], data->rms_vel[0], data->rms_vel[1],
			data->rms_vel[2], data->temperature, data->battery,
			data->sample_rate, data->total_samples, data->sensitivity);

	return json;
}
/* HANDLE JSON */

/* HANDLE GSM */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == huart1.Instance) {
		MSP_RX_Callback();
	}
	if (huart->Instance == huart2.Instance) {
		GSM_RX_Callback();
	}
}

uint32_t sendTick = 0;
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == huart1.Instance) {
		MSP_TX_Callback();
	}
	if (huart->Instance == huart2.Instance) {
		GSM_TX_Callback();
	}
}

void GSM_RX_Callback() {
    if (GSM_Stream_Index < (int)sizeof(GSM_RX_Buffer) - 1) {
        GSM_RX_Buffer[GSM_Stream_Index++] = GSM_RX_Stream_Data;
        GSM_RX_Buffer[GSM_Stream_Index] = 0;
    } else gsmRxOverflow=1;
	lastRxTick = HAL_GetTick();
	gsmStatus = RX;
	HAL_UART_Receive_IT(&huart2, &GSM_RX_Stream_Data, 1);
}

void GSM_TX_Callback() {
	if (gsmStatus == FREE) {
		gsmStatus = WAITING;
		sendTick = HAL_GetTick();
	}
}

void resetBuffers(void) {
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    GSM_Stream_Index = 0;
    GSM_RX_Buffer[0] = 0;
    gsmRxOverflow=0;
    __set_PRIMASK(mask);
}
uint8_t sendAT(char command[], char answer[]) {
    return sendATWithTimeOut(command, answer, GSM_TIMEOUT);
}
uint8_t sendATWithTimeOut(char command[], char answer[], uint32_t timeout_ms) {
    resetBuffers();
    gsmStatus = WAITING;
    HAL_UART_Receive_IT(&huart2, &GSM_RX_Stream_Data, 1);
    /* Issue once. Unsolicited modem input must not prevent transmission. */
    size_t length = strlen(command), sent = 0;
    while (sent < length) {
        uint16_t n = length - sent > 64 ? 64 : (uint16_t)(length - sent);
        HAL_IWDG_Refresh(&hiwdg);
        if (HAL_UART_Transmit(&huart2, (uint8_t *)command + sent, n, 200) != HAL_OK) {
            gsmStatus = FREE; return 0;
        }
        sent += n;
    }
    uint8_t matched = 0;
    uint32_t began = HAL_GetTick();
    while (HAL_GetTick() - began < timeout_ms) {
        HAL_IWDG_Refresh(&hiwdg);
        Process_LoRa_Ring();
        if (strstr((char *)GSM_RX_Buffer, answer)) { matched = 1; break; }
        if (strstr((char *)GSM_RX_Buffer, "ERROR")) break;
        if (huart2.RxState == HAL_UART_STATE_READY) {
            __HAL_UART_CLEAR_OREFLAG(&huart2);
            HAL_UART_Receive_IT(&huart2, &GSM_RX_Stream_Data, 1);
        }
    }
    gsmStatus = FREE;
    return matched;
}

void directTransmit(char *cmd) {
	resetBuffers();
	HAL_UART_Transmit(&huart2, (uint8_t*) cmd, strlen(cmd), 1000);
	HAL_UART_Receive(&huart2, GSM_RX_Buffer, sizeof(GSM_RX_Buffer), 1000);

	gsmStatus = FREE;
}

uint8_t GSM_Setup_PDP_Context(char *apn, char *user, char *pwd) {
	char command[200];

	snprintf(command, sizeof(command), "AT+CGAUTH=1,1,\"%s\",\"%s\"\r\n", user,
			pwd);
	sendAT(command, "OK");
	memset(command, 0, sizeof(command));

	snprintf(command, sizeof(command), "AT+CGDCONT=1,\"IP\",\"%s\"\r\n", apn);

	if (sendAT(command, "OK")) {
		DEBUG_PRINT("CGDCONT is OK\r\n");
		return 1;

	}
	memset(command, 0, sizeof(command));

	return 0;
}

uint8_t isGprsConnected() {
	if (!sendAT("AT+NETOPEN?\r\n", "+NETOPEN: 1")) {
		return 0;
	}

	HAL_Delay(100);

	if (!sendAT("AT+IPADDR\r\n", "OK")) {
		return 0;
	}

	// Alternatively, use this command to show PDP address
	// if (!sendAT("AT+CGPADDR=1\r\n", "OK")) {
	//    return false;
	// }

	return 1;
}

void GSM_PDP_Context_Activate(char *apn, char *user, char *pwd) {
	uint8_t ATisOK = 0;
	uint8_t CGREGisOK = 0;
	uint8_t CGDCONTisOK = 0;
	uint8_t CGACTisOK = 0;

	if (sendAT("AT\r\n", "OK")) {
		ATisOK = 1;
		DEBUG_PRINT("AT is OK\r\n");
	}

	if (ATisOK) {

		GSM_Disconnect_TCP();

		sendAT("AT+CPIN?\r\n", "OK");
		DEBUG_PRINT((char*) GSM_RX_Buffer);

		sendAT("AT+CSQ\r\n", "OK");
		DEBUG_PRINT((char*) GSM_RX_Buffer);

		if (sendAT("AT+CGREG?\r\n", "+CGREG: 0,1")) {
			CGREGisOK = 1;
			DEBUG_PRINT("CGREG is OK\r\n");
		}
	}

	sendAT("AT+CPSI?\r\n", "OK");
	DEBUG_PRINT((char*) GSM_RX_Buffer);

	if (ATisOK && CGREGisOK) {
		CGDCONTisOK = GSM_Setup_PDP_Context(apn, user, pwd);
	}

	if (ATisOK && CGREGisOK && CGDCONTisOK) {
		directTransmit("AT+CGATT=1\r\n");
		directTransmit("AT+CGACT=1,1\r\n");

		if (sendAT("AT+CGACT=?\r\n", "OK")) {
			CGACTisOK = 1;
			DEBUG_PRINT("CGACT is OK\r\n");
		}
		sendAT("AT+CGACT=?\r\n", "OK");
		DEBUG_PRINT((char*) GSM_RX_Buffer);
	}
}

uint8_t GSM_Connect_TCP(char *apn, char *user, char *pwd) {
	GSM_Disconnect_TCP();

	if (!GSM_Setup_PDP_Context(apn, user, pwd))
		return 0;

	if (!sendAT("AT+CIPMODE=0\r\n", "OK"))
		return 0;

	if (!sendAT("AT+CIPSENDMODE=0\r\n", "OK"))
		return 0;

	if (!sendAT("AT+CIPCCFG=10,0,0,0,1,0,75000\r\n", "OK"))
		return 0;

	if (!sendAT("AT+CIPTIMEOUT=75000,15000,15000\r\n", "OK"))
		return 0;

	if (!sendAT("AT+NETOPEN\r\n", "+NETOPEN: 0"))
		return 0;

	return 1;
}

uint8_t GSM_Disconnect_TCP() {
	if (!sendAT("AT+NETCLOSE\r\n", "+NETCLOSE: 0")) {
		return 0;
	}

	return 1;
}

uint8_t GSM_Modem_Connect(char *host, uint16_t port) {
	if (!sendAT("AT+CIPRXGET=1\r\n", "OK")) {
		return 0;
	}

	// Estabelecer uma conexão em modo multi-socket
	char cmd[128];
	snprintf(cmd, sizeof(cmd), "AT+CIPOPEN=1,\"TCP\",\"%s\",%d\r\n", host,
			port);
	if (sendAT(cmd, "OK")) {
		DEBUG_PRINT("CIPOPEN!...");
		return 1;
	}

	return 0;
}

// Função para enviar dados via modem
uint8_t GSM_Modem_Send(char *buff) {
	char cmd[64];
	snprintf(cmd, sizeof(cmd), "AT+CIPSEND=1,%d\r\n", (uint16_t) strlen(buff));
	directTransmit(cmd);
	directTransmit(buff);

	DEBUG_PRINT((char*) GSM_RX_Buffer);

	uint32_t sendTick = HAL_GetTick();
	while (sendTick + GSM_TIMEOUT > HAL_GetTick()) {
		if (strstr((char*) GSM_RX_Buffer, "OK")) {
			DEBUG_PRINT("OK\r\n");
			return 1;
		}
	}
	return 0;
}

// Função para ler dados do modem
char* GSM_Modem_Read(size_t size) {
	char *readReturn = malloc(size);

	char cmd[64];
	snprintf(cmd, sizeof(cmd), "AT+CIPRXGET=2,1,%d\r\n", (uint16_t) size);
	if (!sendAT(cmd, "OK")) {
		return 0;
	}

	strcpy(readReturn, (char*) GSM_RX_Buffer);
	return readReturn;
}

// Função para obter a quantidade de dados disponíveis no modem
size_t GMS_GET_MODEM_AVAILABLE_SIZE() {
	char cmd[64];
	snprintf(cmd, sizeof(cmd), "AT+CIPRXGET=4,1\r\n");

	size_t result = 0;

	if (sendAT(cmd, "OK")) {
		//result = stream_get_int_before('\n');
	}

	return result;
}

// Função para verificar se o modem está conectado
uint8_t isModemConnected() {
	if (sendAT("AT+CIPCLOSE?\r\n", "OK"))
		return 1;
	return 0;
}

// Função para realizar POST request
uint8_t GSM_Modem_HTTP_Post(char *host, uint16_t port, char *path,
		char *json_data) {
	if (!GSM_Modem_Connect(host, port)) {
		return 0;
	}

	char header[256];
	snprintf(header, sizeof(header), "POST %s HTTP/1.1\r\n"
			"Host: %s:%d\r\n"
			"Content-Type: application/json\r\n"
			"Content-Length: %d\r\n\r\n", path, host, port, strlen(json_data));

	if (GSM_Modem_Send(header) == 0) {
		return 0;
	}

	if (GSM_Modem_Send(json_data) == 0) {
		return 0;
	}

	size_t response_size = GMS_GET_MODEM_AVAILABLE_SIZE();
	if (response_size > 0) {
		char response[response_size + 1];
		GSM_Modem_Read(response_size);
		response[response_size] = '\0';
	}

	return 1;
}

// Função para enviar dados via modem
uint8_t GSM_HTTP_Send(char *buff) {
	char command[200];
	sprintf(command, "AT+HTTPDATA=%d,5000\r\n", strlen(buff));

	DEBUG_PRINT(command);

	//directTransmit(command);
	sendAT(command, "\r\n");
	//directTransmit(buff);
	sendAT(buff, "\r\n");

	//uint32_t previousTick = HAL_GetTick();
	//while (previousTick + timeOut > HAL_GetTick()) {
	//if (strstr((char*) GSM_RX_Buffer, "OK")) {
	//return 1;
	//}
	//}
	return 0;
}

char* GSM_Send_HTTP_GET() {
	static char read[100];
	uint8_t httpINITisOK = 0;

	if (sendAT("AT+HTTPINIT\r\n", "OK")) {
		httpINITisOK = 1;
		DEBUG_PRINT("HTTP Init!\r\n");
	}

	if (httpINITisOK) {
		sendAT(
				"AT+HTTPPARA=\"URL\",\"http://ec2-35-88-115-76.us-west-2.compute.amazonaws.com:8080/data/test\"\r\n",
				"OK");
		sendAT("AT+HTTPACTION=0\r\n", "OK");

		sendAT("AT+HTTPHEAD\r\n", "OK");

		sendAT("AT+HTTPREAD\r\n", "OK");
		DEBUG_PRINT((char*) GSM_RX_Buffer);

		strncpy(read, (char*) GSM_RX_Buffer, sizeof(read) - 1);
		read[sizeof(read) - 1] = '\0';

		sendAT("AT+HTTPTERM\r\n", "OK");
	}

	return read;
}
uint16_t GSM_Send_HTTP_POST(char *json) {
    uint16_t status = 0;
    char command[64];
    /* Close a previous interrupted HTTP session; ERROR here is harmless. */
    sendATWithTimeOut("AT+HTTPTERM\r\n", "OK", 3000);
    if (!sendATWithTimeOut("AT+HTTPINIT\r\n", "OK", 10000)) return 0;
    if (!sendATWithTimeOut("AT+HTTPPARA=\"URL\",\"http://ec2-35-88-115-76.us-west-2.compute.amazonaws.com:8080/data/register\"\r\n", "OK", 5000)) goto done;
    if (!sendATWithTimeOut("AT+HTTPPARA=\"CONTENT\",\"application/json\"\r\n", "OK", 5000)) goto done;
    snprintf(command, sizeof(command), "AT+HTTPDATA=%u,10000\r\n", (unsigned)strlen(json));
    if (!sendATWithTimeOut(command, "DOWNLOAD", 5000)) goto done;
    if (!sendATWithTimeOut(json, "OK", 10000)) goto done;
    if (!sendATWithTimeOut("AT+HTTPACTION=1\r\n", "OK", 10000)) goto done;
    {
        uint32_t began = HAL_GetTick();
        while (HAL_GetTick() - began < 60000) {
            HAL_IWDG_Refresh(&hiwdg);
            Process_LoRa_Ring();
            status = (uint16_t)Delivery_HttpStatus((char *)GSM_RX_Buffer);
            if (status) break;
        }
    }
    if(status==201 && uploadRecord.bytes[1]==2 && (uploadRecord.bytes[0]=='S'||uploadRecord.bytes[0]=='D'||uploadRecord.bytes[0]=='M')) {
        /* Native A76xx returns an initial OK before HTTPREAD data. Wait for the
           counted complete body and terminal marker, never the first OK alone. */
        if(sendATWithTimeOut("AT+HTTPREAD=0,400\r\n","+HTTPREAD:",10000)) {
            uint32_t began=HAL_GetTick();
            while(HAL_GetTick()-began<10000) {
                HAL_IWDG_Refresh(&hiwdg);Process_LoRa_Ring();const char *body;size_t bytes;
                if(gsmRxOverflow) break;
                if(ServerReplyV2_HttpBody((const char *)GSM_RX_Buffer,(size_t)GSM_Stream_Index,&body,&bytes)) {
                    gatewayServerReplyLength=ServerReplyV2_Make(uploadRecord.bytes,
                        DeliveryFrame_Length(uploadRecord.bytes,sizeof(uploadRecord.bytes)),body,bytes,gatewayServerReply,sizeof(gatewayServerReply));break;
                }
                if(strstr((char *)GSM_RX_Buffer,"ERROR")) break;
            }
        }
    }
done:
    sendATWithTimeOut("AT+HTTPTERM\r\n", "OK", 3000);
    return status;
}

/* HANDLE GSM */
void SENDING_ACK(const void *packet, uint16_t length) {
    uint8_t ack[DELIVERY_ACK_SIZE];
    DeliveryFrame_Receipt(ack, packet, length,'A');
    HAL_IWDG_Refresh(&hiwdg);
    uint8_t sent = LoRa_transmit(&myLoRa, ack, sizeof(ack), 200);
    LoRa_startReceiving(&myLoRa);
    DEBUG_PRINT(sent ? "LoRa ACK sent\r\n" : "LoRa ACK timeout: stored packet retained\r\n");
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin) {
    if (GPIO_Pin == DIO_Pin) lora_irq_pending = 1;
}

void BlinkLed(void) {
	HAL_GPIO_WritePin(DEBUG_LED_GPIO_Port, DEBUG_LED_Pin, GPIO_PIN_SET);
	led_on_timestamp = HAL_GetTick();
	led_is_on = 1;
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
