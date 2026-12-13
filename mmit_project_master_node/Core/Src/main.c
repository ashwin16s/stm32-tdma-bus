/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : MASTER node - Energy-Aware Adaptive TDMA over RS-485
  *                   with one LED per slave node (blinks when that node replies)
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

/* ---- Network / TDMA parameters ---- */
#define NUM_NODES           3
#define TOTAL_SLOTS         12
#define SLOT_DURATION_MS    300
#define MIN_SLOTS           1
#define RESP_TIMEOUT_MS     50      /* max wait for a slave reply            */
#define ADC_MAX             4095U   /* slaves send raw 12-bit ADC value      */

/* ---- Scheduler mode: switch to MODE_FIXED for the baseline test ---- */
#define MODE_FIXED          0
#define MODE_ADAPTIVE       1
#define SCHEDULER_MODE      MODE_ADAPTIVE

/* ---- LED pins ----
 * If you label the pins in the .ioc (LED_RX, NODE1_LED, NODE2_LED, NODE3_LED)
 * CubeMX defines these in main.h and the defaults below are ignored.
 * Otherwise these defaults are used:
 *   LED_RX    = PC13  (onboard LED, active-low)  : continuous heartbeat
 *   NODE1_LED = PB12  (external LED, active-high): blinks when node 1 replies
 *   NODE2_LED = PB13  (external LED, active-high): blinks when node 2 replies
 *   NODE3_LED = PB14  (external LED, active-high): blinks when node 3 replies
 * External LED wiring: pin -> 330 ohm -> LED anode, LED cathode -> GND.      */
#ifndef LED_RX_Pin
#define LED_RX_Pin          GPIO_PIN_13
#define LED_RX_GPIO_Port    GPIOC
#endif
#ifndef NODE1_LED_Pin
#define NODE1_LED_Pin       GPIO_PIN_12
#define NODE1_LED_GPIO_Port GPIOB
#endif
#ifndef NODE2_LED_Pin
#define NODE2_LED_Pin       GPIO_PIN_13
#define NODE2_LED_GPIO_Port GPIOB
#endif
#ifndef NODE3_LED_Pin
#define NODE3_LED_Pin       GPIO_PIN_14
#define NODE3_LED_GPIO_Port GPIOB
#endif

/* Onboard LED is active-low */
#define LED_ON_LEVEL        GPIO_PIN_RESET
#define LED_OFF_LEVEL       GPIO_PIN_SET
/* External node LEDs are active-high */
#define NLED_ON_LEVEL       GPIO_PIN_SET
#define NLED_OFF_LEVEL      GPIO_PIN_RESET

#define LED_BLINK_MS        200     /* was 80: longer flash = brighter and easier to see (slot = 300 ms) */
#define HEARTBEAT_MS        1000    /* was 500: slower onboard heartbeat toggle */

/* ---- Protocol ---- */
#define START_BYTE          0xAA
#define BROADCAST_ID        0xFF

#define CMD_ENERGY_REQ      0x01    /* master -> slave : send energy         */
#define CMD_SCHEDULE        0x02    /* master -> all   : new slot allocation */
#define CMD_SLOT_GRANT      0x03    /* master -> slave : your slot, send data*/

/* Packet lengths
 * Energy request : AA | ID | 01 | XOR                          (4 bytes)
 * Energy reply   : AA | ID | E_MSB | E_LSB | XOR               (5 bytes)
 * Schedule bcast : AA | FF | 02 | S1 | S2 | S3 | XOR           (7 bytes)
 * Slot grant     : AA | ID | 03 | SLOT_NO | XOR                (5 bytes)
 * Data reply     : AA | ID | 03 | D_MSB | D_LSB | XOR          (6 bytes)
 */
#define ENERGY_REQ_LEN      4
#define ENERGY_RESP_LEN     5
#define SCHEDULE_PKT_LEN    (4 + NUM_NODES)
#define GRANT_PKT_LEN       5
#define DATA_RESP_LEN       6

#define RX_BUF_SIZE         32

#if (TOTAL_SLOTS < (NUM_NODES * MIN_SLOTS))
#error "TOTAL_SLOTS must be >= NUM_NODES * MIN_SLOTS"
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */

/* ---- UART receive buffers ---- */
uint8_t           rx_buf[RX_BUF_SIZE];          /* filled by HAL interrupt   */
volatile uint8_t  rx_pkt[RX_BUF_SIZE];          /* copy for main loop        */
volatile uint16_t rx_len   = 0;
volatile uint8_t  rx_ready = 0;

/* ---- Node state (watch these in Live Expressions) ---- */
volatile uint16_t node_energy_raw[NUM_NODES];   /* raw ADC from slave        */
volatile uint8_t  node_energy_pct[NUM_NODES];   /* 0..100 %                  */
volatile uint8_t  node_valid[NUM_NODES];        /* 1 = replied this cycle    */
volatile uint8_t  slot_alloc[NUM_NODES];        /* slots per node this frame */
volatile uint8_t  slot_order[TOTAL_SLOTS];      /* node ID per slot, 0=idle  */
volatile uint16_t node_data[NUM_NODES];         /* last data word received   */
volatile uint8_t  current_slot = 0;
volatile uint8_t  active_nodes = 0;

/* ---- Statistics for the testing chapter ---- */
volatile uint32_t frame_count = 0;
volatile uint32_t poll_failures[NUM_NODES];     /* energy poll timeout/error */
volatile uint32_t grants_sent[NUM_NODES];       /* slots granted             */
volatile uint32_t data_received[NUM_NODES];     /* valid data replies        */
volatile uint32_t data_failures[NUM_NODES];     /* missed/corrupt data slots */

/* ---- LED state ---- */
static uint32_t nled_off_time[NUM_NODES];       /* per-node LEDs             */
static uint8_t  nled_active[NUM_NODES];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static uint8_t XOR_Checksum(const volatile uint8_t *buf, uint16_t len);
static void    NodeLED_Blink(uint8_t idx);
static void    LED_Update(void);
static void    RS485_StartReceive(void);
static void    RS485_Send(uint8_t *data, uint16_t len);
static uint8_t RS485_WaitResponse(uint16_t expected_len, uint32_t timeout_ms);
static uint8_t Poll_Node(uint8_t node_id);
static uint8_t Compute_Schedule(void);
static void    Build_Slot_Order(void);
static void    Broadcast_Schedule(void);
static void    Run_TDMA_Frame(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Lookup tables so node index 0..2 maps to its LED pin */
static GPIO_TypeDef *const NLED_PORT[NUM_NODES] =
  { NODE1_LED_GPIO_Port, NODE2_LED_GPIO_Port, NODE3_LED_GPIO_Port };
static const uint16_t NLED_PIN[NUM_NODES] =
  { NODE1_LED_Pin, NODE2_LED_Pin, NODE3_LED_Pin };

/* ======================= Low-level RS-485 layer ======================= */

static uint8_t XOR_Checksum(const volatile uint8_t *buf, uint16_t len)
{
  uint8_t c = 0;
  for (uint16_t i = 0; i < len; i++)
  {
    c ^= buf[i];
  }
  return c;
}

/* ======================= LEDs (non-blocking) ======================= */

/* Per-node LED: blinks when THAT node replied (idx 0..2 = node 1..3) */
static void NodeLED_Blink(uint8_t idx)
{
  HAL_GPIO_WritePin(NLED_PORT[idx], NLED_PIN[idx], NLED_ON_LEVEL);
  nled_off_time[idx] = HAL_GetTick() + LED_BLINK_MS;
  nled_active[idx]   = 1;
}

/* Called from every waiting loop: switches finished blinks off */
static void LED_Update(void)
{
  uint32_t now = HAL_GetTick();

  /* Onboard LED (PC13): continuous heartbeat, toggles every 500 ms.
   * LED_Update() runs from every waiting loop, so it keeps going.   */
  static uint32_t hb_time = 0;
  if ((now - hb_time) >= HEARTBEAT_MS)
  {
    hb_time = now;
    HAL_GPIO_TogglePin(LED_RX_GPIO_Port, LED_RX_Pin);
  }

  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    if (nled_active[i] && (int32_t)(now - nled_off_time[i]) >= 0)
    {
      HAL_GPIO_WritePin(NLED_PORT[i], NLED_PIN[i], NLED_OFF_LEVEL);
      nled_active[i] = 0;
    }
  }
}

/* Arm interrupt reception (receive until line goes idle) */
static void RS485_StartReceive(void)
{
  rx_ready = 0;
  HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
}

/* Drive the bus, send, release the bus, go back to listening */
static void RS485_Send(uint8_t *data, uint16_t len)
{
  HAL_UART_AbortReceive(&huart1);                              /* stop RX while driving */
  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_SET); /* DE=RE=1 : transmit    */

  HAL_UART_Transmit(&huart1, data, len, 100);
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)  /* last stop bit out     */
  {
  }

  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_RESET); /* DE=RE=0 : receive   */
  RS485_StartReceive();
}

/* Returns 1 if a packet of the expected length arrived before the timeout */
static uint8_t RS485_WaitResponse(uint16_t expected_len, uint32_t timeout_ms)
{
  uint32_t t0 = HAL_GetTick();
  while (!rx_ready)
  {
    LED_Update();
    if ((HAL_GetTick() - t0) >= timeout_ms)
    {
      return 0;
    }
  }
  return (rx_len == expected_len) ? 1 : 0;
}

/* UART receive-to-idle callback: copy packet, flag main loop, re-arm */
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

/* On noise / framing / overrun errors, just restart reception */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    HAL_UARTEx_ReceiveToIdle_IT(&huart1, rx_buf, RX_BUF_SIZE);
  }
}

/* ======================= Energy collection ======================= */

/* Ask one slave for its energy; returns 1 on a valid reply */
static uint8_t Poll_Node(uint8_t node_id)
{
  uint8_t idx = node_id - 1;
  uint8_t req[ENERGY_REQ_LEN] = { START_BYTE, node_id, CMD_ENERGY_REQ, 0 };
  req[3] = XOR_Checksum(req, 3);

  RS485_Send(req, ENERGY_REQ_LEN);

  if (!RS485_WaitResponse(ENERGY_RESP_LEN, RESP_TIMEOUT_MS) ||
      rx_pkt[0] != START_BYTE ||
      rx_pkt[1] != node_id   ||
      XOR_Checksum(rx_pkt, 4) != rx_pkt[4])
  {
    node_valid[idx] = 0;          /* don't reuse stale energy as fresh */
    poll_failures[idx]++;
    return 0;
  }

  uint16_t raw = ((uint16_t)rx_pkt[2] << 8) | rx_pkt[3];
  if (raw > ADC_MAX)
  {
    raw = ADC_MAX;
  }

  node_energy_raw[idx] = raw;
  node_energy_pct[idx] = (uint8_t)(((uint32_t)raw * 100U) / ADC_MAX);
  node_valid[idx]      = 1;
  NodeLED_Blink(idx);             /* this node's own LED    */
  return 1;
}

/* ======================= TDMA scheduler ======================= */

/* Fills slot_alloc[]. Returns number of active nodes. */
static uint8_t Compute_Schedule(void)
{
  uint8_t  active = 0;
  uint32_t sumE   = 0;

  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    slot_alloc[i] = 0;
    if (node_valid[i])
    {
      active++;
      sumE += node_energy_pct[i];
    }
  }
  if (active == 0)
  {
    return 0;
  }

#if (SCHEDULER_MODE == MODE_FIXED)
  /* ---- Baseline: equal share for every active node ---- */
  uint8_t base  = TOTAL_SLOTS / active;
  uint8_t extra = TOTAL_SLOTS % active;
  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    if (node_valid[i])
    {
      slot_alloc[i] = base + ((extra > 0) ? 1 : 0);
      if (extra > 0) extra--;
    }
  }
#else
  /* ---- Energy-weighted allocation with minimum guarantee ----
   * S_i* = S_min + S_remaining * E_i / sum(E)
   * floor first, then hand out leftovers by largest remainder.   */
  uint8_t  remaining = TOTAL_SLOTS - (active * MIN_SLOTS);
  uint32_t sumW      = (sumE > 0) ? sumE : active;  /* all empty -> equal */
  int32_t  frac[NUM_NODES];
  uint8_t  assigned  = 0;

  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    frac[i] = -1;
    if (node_valid[i])
    {
      uint32_t w   = (sumE > 0) ? node_energy_pct[i] : 1;
      uint32_t num = (uint32_t)remaining * w;
      slot_alloc[i] = MIN_SLOTS + (uint8_t)(num / sumW);
      frac[i]       = (int32_t)(num % sumW);
      assigned     += slot_alloc[i];
    }
  }

  uint8_t leftover = TOTAL_SLOTS - assigned;
  while (leftover > 0)
  {
    int8_t best = -1;
    for (uint8_t i = 0; i < NUM_NODES; i++)
    {
      if (frac[i] >= 0 && (best < 0 || frac[i] > frac[best]))
      {
        best = (int8_t)i;
      }
    }
    if (best < 0) break;
    slot_alloc[best]++;
    frac[best] = -1;              /* each node gets at most one extra */
    leftover--;
  }
#endif

  return active;
}

/* Interleave slots (1,2,3,1,2,3,1,...) so no node waits too long */
static void Build_Slot_Order(void)
{
  uint8_t left[NUM_NODES];
  uint8_t s = 0;

  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    left[i] = slot_alloc[i];
  }

  while (s < TOTAL_SLOTS)
  {
    uint8_t placed = 0;
    for (uint8_t i = 0; i < NUM_NODES && s < TOTAL_SLOTS; i++)
    {
      if (left[i] > 0)
      {
        slot_order[s++] = i + 1;
        left[i]--;
        placed = 1;
      }
    }
    if (!placed) break;
  }
  while (s < TOTAL_SLOTS)
  {
    slot_order[s++] = 0;          /* idle slot */
  }
}

/* Tell all slaves their new slot counts (no reply expected) */
static void Broadcast_Schedule(void)
{
  uint8_t pkt[SCHEDULE_PKT_LEN];

  pkt[0] = START_BYTE;
  pkt[1] = BROADCAST_ID;
  pkt[2] = CMD_SCHEDULE;
  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    pkt[3 + i] = slot_alloc[i];
  }
  pkt[3 + NUM_NODES] = XOR_Checksum(pkt, 3 + NUM_NODES);

  RS485_Send(pkt, SCHEDULE_PKT_LEN);
  HAL_Delay(5);                   /* let slaves process it */
}

/* One TDMA frame: master grants each slot, only that slave may talk */
static void Run_TDMA_Frame(void)
{
  for (uint8_t s = 0; s < TOTAL_SLOTS; s++)
  {
    uint32_t slot_start = HAL_GetTick();
    uint8_t  node_id    = slot_order[s];
    current_slot = s;

    if (node_id != 0)
    {
      uint8_t idx = node_id - 1;
      uint8_t grant[GRANT_PKT_LEN] = { START_BYTE, node_id, CMD_SLOT_GRANT, s, 0 };
      grant[4] = XOR_Checksum(grant, 4);

      RS485_Send(grant, GRANT_PKT_LEN);
      grants_sent[idx]++;

      if (RS485_WaitResponse(DATA_RESP_LEN, RESP_TIMEOUT_MS) &&
          rx_pkt[0] == START_BYTE     &&
          rx_pkt[1] == node_id        &&
          rx_pkt[2] == CMD_SLOT_GRANT &&
          XOR_Checksum(rx_pkt, 5) == rx_pkt[5])
      {
        node_data[idx] = ((uint16_t)rx_pkt[3] << 8) | rx_pkt[4];
        data_received[idx]++;
        NodeLED_Blink(idx);       /* this node's own LED    */
      }
      else
      {
        data_failures[idx]++;
      }
    }

    /* hold until the slot period ends */
    while ((HAL_GetTick() - slot_start) < SLOT_DURATION_MS)
    {
      LED_Update();
    }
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
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */

  /* Make sure the LED pins are real outputs (MX_GPIO_Init only sets up TX_EN) */
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  GPIO_InitTypeDef led_init = {0};
  led_init.Mode  = GPIO_MODE_OUTPUT_PP;
  led_init.Pull  = GPIO_NOPULL;
  led_init.Speed = GPIO_SPEED_FREQ_LOW;
  led_init.Pin   = LED_RX_Pin;
  HAL_GPIO_Init(LED_RX_GPIO_Port, &led_init);
  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    led_init.Pin = NLED_PIN[i];
    HAL_GPIO_Init(NLED_PORT[i], &led_init);
  }

  /* all LEDs off at start */
  HAL_GPIO_WritePin(LED_RX_GPIO_Port, LED_RX_Pin, LED_OFF_LEVEL);
  for (uint8_t i = 0; i < NUM_NODES; i++)
  {
    HAL_GPIO_WritePin(NLED_PORT[i], NLED_PIN[i], NLED_OFF_LEVEL);
  }

  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_RESET);  /* start in receive mode */
  RS485_StartReceive();

  /* Start-up check: all four LEDs blink together 5 times (about 3 s).
   * This also gives the slaves time to finish their own start-up blinks. */
  for (uint8_t b = 0; b < 5; b++)
  {
    HAL_GPIO_WritePin(LED_RX_GPIO_Port, LED_RX_Pin, LED_ON_LEVEL);
    for (uint8_t i = 0; i < NUM_NODES; i++)
    {
      HAL_GPIO_WritePin(NLED_PORT[i], NLED_PIN[i], NLED_ON_LEVEL);
    }
    HAL_Delay(300);
    HAL_GPIO_WritePin(LED_RX_GPIO_Port, LED_RX_Pin, LED_OFF_LEVEL);
    for (uint8_t i = 0; i < NUM_NODES; i++)
    {
      HAL_GPIO_WritePin(NLED_PORT[i], NLED_PIN[i], NLED_OFF_LEVEL);
    }
    HAL_Delay(300);
  }
  HAL_Delay(500);                 /* margin for slaves to be ready */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    LED_Update();

    /* 1. Collect energy from every slave */
    for (uint8_t n = 1; n <= NUM_NODES; n++)
    {
      Poll_Node(n);
      HAL_Delay(2);
    }

    /* 2. Compute allocation */
    active_nodes = Compute_Schedule();
    if (active_nodes == 0)
    {
      HAL_Delay(500);             /* nobody answered - retry */
      LED_Update();
      continue;
    }

    /* 3. Build slot order and tell the slaves */
    Build_Slot_Order();
    Broadcast_Schedule();

    /* 4. Run one TDMA frame (12 x 300 ms) */
    Run_TDMA_Frame();
    frame_count++;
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
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(TX_EN_GPIO_Port, TX_EN_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : TX_EN_Pin */
  GPIO_InitStruct.Pin = TX_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(TX_EN_GPIO_Port, &GPIO_InitStruct);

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
