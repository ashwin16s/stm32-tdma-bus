/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : SLAVE 2 (NODE_ID = 2) - Energy-Aware Adaptive TDMA / RS-485
  *                   Blue Pill (STM32F103C8), simulated energy, no ADC needed.
  *
  *  Simulated energy: see START_PCT[] / DRAIN_PCT[] (index NODE_ID-1).
  *  Edit START_PCT[] / DRAIN_PCT[] below to change it.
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
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* ---- THIS BOARD'S ID ---- */
#define NODE_ID             2

#define NUM_NODES           3
#define ADC_MAX             4095U   /* master expects a 0..4095 scale        */
#define REPLY_DELAY_MS      1       /* let master release the bus first      */

/* ---- Simulated energy (percent): index 0 = node 1, 1 = node 2, 2 = node 3 ---- */
static const uint8_t START_PCT[NUM_NODES] = { 100, 70, 40 };
static const uint8_t DRAIN_PCT[NUM_NODES] = {   4,  2,  1 };   /* % lost per frame */

/* ---- Pins ----
 * If you label the pins in the .ioc (TX_EN, LED_SLOT) CubeMX defines them in
 * main.h and these defaults are ignored. Otherwise:
 *   TX_EN    = PA8  -> MAX485 DE + RE (tied together)
 *   LED_SLOT = PC13 -> onboard LED (active-low)                              */
#ifndef TX_EN_Pin
#define TX_EN_Pin           GPIO_PIN_8
#define TX_EN_GPIO_Port     GPIOA
#endif
#ifndef LED_SLOT_Pin
#define LED_SLOT_Pin        GPIO_PIN_13
#define LED_SLOT_GPIO_Port  GPIOC
#endif

/* External LED (blinks together with the onboard LED).
 * Default PB0, wired: PB0 -> 330 ohm -> LED anode, LED cathode -> GND.
 * If you label PB0 as LED_EXT in the .ioc, CubeMX defines these instead.   */
#ifndef LED_EXT_Pin
#define LED_EXT_Pin         GPIO_PIN_0
#define LED_EXT_GPIO_Port   GPIOB
#endif

/* Onboard LED (PC13) is active-low; external LED (PB0) is active-high. */
#define LED_ON_LEVEL        GPIO_PIN_RESET
#define LED_OFF_LEVEL       GPIO_PIN_SET
#define EXT_ON_LEVEL        GPIO_PIN_SET
#define EXT_OFF_LEVEL       GPIO_PIN_RESET
#define LED_BLINK_MS        60

/* ---- Protocol (must match the master) ---- */
#define START_BYTE          0xAA
#define BROADCAST_ID        0xFF

#define CMD_ENERGY_REQ      0x01
#define CMD_SCHEDULE        0x02
#define CMD_SLOT_GRANT      0x03

/* Master -> slave
 *   Energy request : AA | ID | 01 | XOR                  (4 bytes)
 *   Schedule bcast : AA | FF | 02 | S1 | S2 | S3 | XOR   (7 bytes)
 *   Slot grant     : AA | ID | 03 | SLOT | XOR           (5 bytes)
 * Slave -> master
 *   Energy reply   : AA | ID | E_MSB | E_LSB | XOR       (5 bytes)
 *   Data reply     : AA | ID | 03 | D_MSB | D_LSB | XOR  (6 bytes)
 */
#define ENERGY_REQ_LEN      4
#define SCHEDULE_PKT_LEN    (4 + NUM_NODES)
#define GRANT_PKT_LEN       5

#define RX_BUF_SIZE         32

#if (NODE_ID < 1) || (NODE_ID > NUM_NODES)
#error "NODE_ID must be 1..NUM_NODES"
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

uint8_t           rx_buf[RX_BUF_SIZE];          /* filled by HAL interrupt   */
volatile uint8_t  rx_pkt[RX_BUF_SIZE];          /* copy for main loop        */
volatile uint16_t rx_len   = 0;
volatile uint8_t  rx_ready = 0;

/* ---- State (watch in Live Expressions) ---- */
volatile uint8_t  energy_pct   = 0;             /* simulated energy %        */
volatile uint16_t energy_raw   = 0;             /* value sent to the master  */
volatile uint8_t  my_slots     = 0;             /* slots granted this frame  */
volatile uint16_t data_counter = 0;             /* payload sent in slots     */
volatile uint32_t energy_replies = 0;
volatile uint32_t slot_replies   = 0;
volatile uint32_t schedules_rx   = 0;
volatile uint32_t bad_packets    = 0;

/* ---- LED state ---- */
static uint32_t led_off_time = 0;
static uint8_t  led_active   = 0;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t  XOR_Checksum(const uint8_t *buf, uint16_t len);
static void     LED_Blink(void);
static void     LED_Update(void);
static void     RS485_StartReceive(void);
static void     RS485_Send(uint8_t *data, uint16_t len);
static uint16_t Simulated_Energy(void);
static void     Process_Packet(const uint8_t *p, uint16_t len);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static uint8_t XOR_Checksum(const uint8_t *buf, uint16_t len)
{
  uint8_t c = 0;
  for (uint16_t i = 0; i < len; i++)
  {
    c ^= buf[i];
  }
  return c;
}

/* ======================= LED (non-blocking) ======================= */

static void LED_Blink(void)
{
  HAL_GPIO_WritePin(LED_EXT_GPIO_Port,  LED_EXT_Pin,  EXT_ON_LEVEL);    /* external LED only */
  led_off_time = HAL_GetTick() + LED_BLINK_MS;
  led_active   = 1;
}

static void LED_Update(void)
{
  if (led_active && (int32_t)(HAL_GetTick() - led_off_time) >= 0)
  {
    HAL_GPIO_WritePin(LED_EXT_GPIO_Port,  LED_EXT_Pin,  EXT_OFF_LEVEL);
    led_active = 0;
  }
}

/* ======================= RS-485 layer ======================= */

static void RS485_StartReceive(void)
{
  HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
}

/* Drive the bus only while sending, then release it and listen again */
static void RS485_Send(uint8_t *data, uint16_t len)
{
  LED_Blink();                                                   /* external LED: transmitting */
  HAL_UART_AbortReceive(&huart1);
  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_SET);   /* DE=RE=1 */

  HAL_UART_Transmit(&huart1, data, len, 100);
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
  {
  }

  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_RESET); /* DE=RE=0 */
  RS485_StartReceive();
}

/* Receive-to-idle callback: copy packet, flag the main loop, re-arm */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART1)
  {
    if (Size > RX_BUF_SIZE)
    {
      Size = RX_BUF_SIZE;
    }
    for (uint16_t i = 0; i < Size; i++)
    {
      rx_pkt[i] = rx_buf[i];
    }
    rx_len   = Size;
    rx_ready = 1;
    HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
  }
}

/* ======================= Simulated energy ======================= */

/* Returns the current simulated energy on the 0..4095 scale, then drains it
 * once. Called once per energy request (= once per TDMA frame).            */
static uint16_t Simulated_Energy(void)
{
  /* ceil(pct * 4095 / 100) so the master's integer division returns pct */
  uint16_t raw = (uint16_t)(((uint32_t)energy_pct * ADC_MAX + 99U) / 100U);

  uint8_t drain = DRAIN_PCT[NODE_ID - 1];
  energy_pct = (energy_pct > drain) ? (uint8_t)(energy_pct - drain) : 0;

  return raw;
}

/* ======================= Packet handling ======================= */

static void Process_Packet(const uint8_t *p, uint16_t len)
{
  if (len < 4 || p[0] != START_BYTE || XOR_Checksum(p, len - 1) != p[len - 1])
  {
    bad_packets++;
    return;
  }

  /* ---- Energy request addressed to me ---- */
  if (len == ENERGY_REQ_LEN && p[1] == NODE_ID && p[2] == CMD_ENERGY_REQ)
  {
    energy_raw = Simulated_Energy();

    uint8_t reply[5];
    reply[0] = START_BYTE;
    reply[1] = NODE_ID;
    reply[2] = (uint8_t)(energy_raw >> 8);
    reply[3] = (uint8_t)(energy_raw & 0xFF);
    reply[4] = XOR_Checksum(reply, 4);

    HAL_Delay(REPLY_DELAY_MS);
    RS485_Send(reply, 5);
    energy_replies++;
  }
  /* ---- Schedule broadcast: store my slot count, no reply ---- */
  else if (len == SCHEDULE_PKT_LEN && p[1] == BROADCAST_ID && p[2] == CMD_SCHEDULE)
  {
    my_slots = p[3 + (NODE_ID - 1)];
    schedules_rx++;
  }
  /* ---- Slot grant addressed to me: transmit data now ---- */
  else if (len == GRANT_PKT_LEN && p[1] == NODE_ID && p[2] == CMD_SLOT_GRANT)
  {
    data_counter++;

    uint8_t reply[6];
    reply[0] = START_BYTE;
    reply[1] = NODE_ID;
    reply[2] = CMD_SLOT_GRANT;
    reply[3] = (uint8_t)(data_counter >> 8);
    reply[4] = (uint8_t)(data_counter & 0xFF);
    reply[5] = XOR_Checksum(reply, 5);

    HAL_Delay(REPLY_DELAY_MS);
    RS485_Send(reply, 6);
    slot_replies++;
  }
  /* anything else (other nodes' traffic) is ignored */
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
  /* USER CODE BEGIN 2 */

  energy_pct = START_PCT[NODE_ID - 1];
  HAL_GPIO_WritePin(LED_SLOT_GPIO_Port, LED_SLOT_Pin, LED_OFF_LEVEL);
  HAL_GPIO_WritePin(LED_EXT_GPIO_Port,  LED_EXT_Pin,  EXT_OFF_LEVEL);
  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_RESET);    /* start in receive */
  RS485_StartReceive();

  /* power-up self-test: one LED flash so you know the board is running */
  for (uint8_t i = 0; i < 5; i++)          /* 5 slow, easy-to-see blinks */
  {
    HAL_GPIO_WritePin(LED_SLOT_GPIO_Port, LED_SLOT_Pin, LED_ON_LEVEL);
    HAL_GPIO_WritePin(LED_EXT_GPIO_Port,  LED_EXT_Pin,  EXT_ON_LEVEL);
    HAL_Delay(300);
    HAL_GPIO_WritePin(LED_SLOT_GPIO_Port, LED_SLOT_Pin, LED_OFF_LEVEL);
    HAL_GPIO_WritePin(LED_EXT_GPIO_Port,  LED_EXT_Pin,  EXT_OFF_LEVEL);
    HAL_Delay(300);
  }

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    LED_Update();

    /* Onboard LED (PC13): continuous heartbeat, toggles every 500 ms */
    {
      static uint32_t hb_time = 0;
      if ((HAL_GetTick() - hb_time) >= 500)
      {
        hb_time = HAL_GetTick();
        HAL_GPIO_TogglePin(LED_SLOT_GPIO_Port, LED_SLOT_Pin);
      }
    }

    if (rx_ready)
    {
      uint8_t  local[RX_BUF_SIZE];
      uint16_t n = rx_len;
      for (uint16_t i = 0; i < n && i < RX_BUF_SIZE; i++)
      {
        local[i] = rx_pkt[i];
      }
      rx_ready = 0;
      Process_Packet(local, n);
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

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_SLOT_GPIO_Port, LED_SLOT_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(LED_EXT_GPIO_Port, LED_EXT_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : TX_EN_Pin */
  GPIO_InitStruct.Pin = TX_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TX_EN_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_SLOT_Pin */
  GPIO_InitStruct.Pin = LED_SLOT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_SLOT_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_EXT_Pin (external LED) */
  GPIO_InitStruct.Pin = LED_EXT_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_EXT_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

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
  /* Diagnostic: onboard LED stays solid ON if the program ends up here */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef g = {0};
  g.Pin   = GPIO_PIN_13;
  g.Mode  = GPIO_MODE_OUTPUT_PP;
  g.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &g);
  HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, GPIO_PIN_RESET);
  while (1)
  {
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
