/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2022 STMicroelectronics.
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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "circbuff.h"
#include "crc.h"
#include <string.h>
#include <stdio.h>
#include <inttypes.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Size of the FDCAN RX payload buffer.
   FDCAN1 is initialised with FDCAN_FRAME_FD_BRS, so HAL_FDCAN_GetRxMessage()
   may write up to 64 payload bytes. The buffer has to be able to take a full
   CAN FD frame even though the host protocol only forwards the first 8. */
#define FDCAN_RX_DATA_SIZE            64U

/* Longest UART burst the frame parser keeps; anything beyond is discarded. */
#define UART_RX_FRAME_MAX             64U

/* Blocking UART transmit timeout for one protocol frame, in ms. */
#define UART_TX_TIMEOUT_MS            100U

/* Upper bound for waiting on a pending CAN TX buffer, in ms. Without a bound
   a bus without an acknowledging node would spin here until the watchdog
   resets the MCU. */
#define FDCAN_TX_PENDING_TIMEOUT_MS   10U

/* Frame markers of the UART wire protocol (little endian on the wire). */
#define MAGIC_HOST_TO_CAN             0xAABBCCDDU
#define MAGIC_CAN_TO_HOST             0xAABBCCDEU

/* Debug traces.
   printf() is deliberately compiled out by default: __io_putchar() is not
   implemented on this board, and newlib's stdout buffer would be allocated
   from the heap and formatted on a 1.5 kB task stack - from inside interrupt
   context in some of the call sites. Configure with -DENABLE_DEBUG_PRINTF
   (CMake: -DENABLE_DEBUG_PRINTF=ON) after providing an __io_putchar(). */
#ifdef ENABLE_DEBUG_PRINTF
  #define DBG_PRINTF(...)   printf(__VA_ARGS__)
#else
  #define DBG_PRINTF(...)   ((void)0)
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
 FDCAN_HandleTypeDef hfdcan1;

IWDG_HandleTypeDef hiwdg;

TIM_HandleTypeDef htim16;

UART_HandleTypeDef huart4;

osThreadId defaultTaskHandle;
/* USER CODE BEGIN PV */
FDCAN_FilterTypeDef sFilterConfig;
FDCAN_RxHeaderTypeDef RxHeader;

uint8_t RxData[FDCAN_RX_DATA_SIZE];

uint8_t rx_circular_buffer[512];
uint8_t uart_byte = 0;

circbuff_t uart_cb;

/* Written from interrupt context, polled by StartDefaultTask() - must be
   volatile so the compiler reloads them on every iteration. */
volatile uint8_t uart_timeout_flag = 0, uart_data_recv = 0;

/* Set when re-arming the UART receiver from an interrupt failed; the task
   loop retries so a single glitch cannot kill the link until the next reset. */
static volatile uint8_t uart_rx_restart_pending = 0;

#pragma pack(push, 1)
typedef struct
{
    uint32_t magic_number; // 0xAABBCCDD
    uint32_t frame_id;
    uint8_t data_len;
    uint8_t data[8];
    uint16_t crc;
} UartCanData;
#pragma pack(pop)
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_FDCAN1_Init(void);
static void MX_UART4_Init(void);
static void MX_TIM16_Init(void);
static void MX_IWDG_Init(void);
void StartDefaultTask(void const * argument);

/* USER CODE BEGIN PFP */
static uint8_t  FDCAN_DlcToLength(uint32_t dlc);
static uint32_t FDCAN_LengthToDlc(uint8_t length);
static void     FDCAN_ForwardRxFrameToUart(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_location);
static void     UART_RearmReceive(void);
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
  MX_FDCAN1_Init();
  MX_UART4_Init();
  MX_TIM16_Init();
  MX_IWDG_Init();
  __HAL_DBGMCU_FREEZE_IWDG();
  /* USER CODE BEGIN 2 */
  circbuff_init(&uart_cb, rx_circular_buffer, sizeof(rx_circular_buffer));
  HAL_UART_Receive_IT(&huart4, &uart_byte, 1);
  HAL_TIM_Base_Start_IT(&htim16);
  /* USER CODE END 2 */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* definition and creation of defaultTask */
  osThreadDef(defaultTask, StartDefaultTask, osPriorityNormal, 0, 384);
  defaultTaskHandle = osThreadCreate(osThread(defaultTask), NULL);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */
  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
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

  /** Configure the main internal regulator output voltage
  */
  HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI|RCC_OSCILLATORTYPE_LSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = RCC_PLLM_DIV1;
  RCC_OscInitStruct.PLL.PLLN = 10;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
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

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief FDCAN1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_FDCAN1_Init(void)
{

  /* USER CODE BEGIN FDCAN1_Init 0 */

  /* USER CODE END FDCAN1_Init 0 */

  /* USER CODE BEGIN FDCAN1_Init 1 */

  /* USER CODE END FDCAN1_Init 1 */
  hfdcan1.Instance = FDCAN1;
  hfdcan1.Init.ClockDivider = FDCAN_CLOCK_DIV1;
  hfdcan1.Init.FrameFormat = FDCAN_FRAME_FD_BRS; //FDCAN_FRAME_CLASSIC;
  hfdcan1.Init.Mode = FDCAN_MODE_NORMAL; //FDCAN_MODE_EXTERNAL_LOOPBACK;  // FDCAN_MODE_NORMAL
  hfdcan1.Init.AutoRetransmission = DISABLE;
  hfdcan1.Init.TransmitPause = ENABLE;
  hfdcan1.Init.ProtocolException = ENABLE;
  hfdcan1.Init.NominalPrescaler = 1;
  hfdcan1.Init.NominalSyncJumpWidth = 40;
  hfdcan1.Init.NominalTimeSeg1 = 119;
  hfdcan1.Init.NominalTimeSeg2 = 40;
  hfdcan1.Init.DataPrescaler = 5;
  hfdcan1.Init.DataSyncJumpWidth = 16;
  hfdcan1.Init.DataTimeSeg1 = 15;
  hfdcan1.Init.DataTimeSeg2 = 16;
  hfdcan1.Init.StdFiltersNbr = 1;
  hfdcan1.Init.ExtFiltersNbr = 1;
  hfdcan1.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
  if (HAL_FDCAN_Init(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN FDCAN1_Init 2 */

  /* USER CODE END FDCAN1_Init 2 */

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
  hiwdg.Init.Prescaler = IWDG_PRESCALER_16;
  hiwdg.Init.Window = 3999;
  hiwdg.Init.Reload = 3999;
  if (HAL_IWDG_Init(&hiwdg) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN IWDG_Init 2 */

  /* USER CODE END IWDG_Init 2 */

}

/**
  * @brief TIM16 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM16_Init(void)
{

  /* USER CODE BEGIN TIM16_Init 0 */

  /* USER CODE END TIM16_Init 0 */

  /* USER CODE BEGIN TIM16_Init 1 */

  /* USER CODE END TIM16_Init 1 */
  htim16.Instance = TIM16;
  htim16.Init.Prescaler = 80;
  htim16.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim16.Init.Period = 100;
  htim16.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim16.Init.RepetitionCounter = 0;
  htim16.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim16) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM16_Init 2 */

  /* USER CODE END TIM16_Init 2 */

}

/**
  * @brief UART4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 921600;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  huart4.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart4.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart4.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_RXOVERRUNDISABLE_INIT;
  huart4.AdvancedInit.OverrunDisable = UART_ADVFEATURE_OVERRUN_DISABLE;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetTxFifoThreshold(&huart4, UART_TXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_SetRxFifoThreshold(&huart4, UART_RXFIFO_THRESHOLD_1_8) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_UARTEx_DisableFifoMode(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */

  /* USER CODE END UART4_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED_OK_GPIO_Port, LED_OK_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : USER_Button_Pin */
  GPIO_InitStruct.Pin = USER_Button_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(USER_Button_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LED_OK_Pin */
  GPIO_InitStruct.Pin = LED_OK_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_OK_GPIO_Port, &GPIO_InitStruct);

}

/* USER CODE BEGIN 4 */

/**
  * @brief  Translate an FDCAN DLC code into a payload length in bytes.
  * @note   CAN FD frames longer than 8 bytes cannot be represented by the
  *         host protocol and are reported as length 0.
  */
static uint8_t FDCAN_DlcToLength(uint32_t dlc)
{
  switch(dlc)
  {
    case FDCAN_DLC_BYTES_0: return 0;
    case FDCAN_DLC_BYTES_1: return 1;
    case FDCAN_DLC_BYTES_2: return 2;
    case FDCAN_DLC_BYTES_3: return 3;
    case FDCAN_DLC_BYTES_4: return 4;
    case FDCAN_DLC_BYTES_5: return 5;
    case FDCAN_DLC_BYTES_6: return 6;
    case FDCAN_DLC_BYTES_7: return 7;
    case FDCAN_DLC_BYTES_8: return 8;
    default:                return 0;
  }
}

/**
  * @brief  Translate a payload length in bytes into an FDCAN DLC code.
  */
static uint32_t FDCAN_LengthToDlc(uint8_t length)
{
  switch(length)
  {
    case 0:  return FDCAN_DLC_BYTES_0;
    case 1:  return FDCAN_DLC_BYTES_1;
    case 2:  return FDCAN_DLC_BYTES_2;
    case 3:  return FDCAN_DLC_BYTES_3;
    case 4:  return FDCAN_DLC_BYTES_4;
    case 5:  return FDCAN_DLC_BYTES_5;
    case 6:  return FDCAN_DLC_BYTES_6;
    case 7:  return FDCAN_DLC_BYTES_7;
    case 8:  return FDCAN_DLC_BYTES_8;
    default: return FDCAN_DLC_BYTES_0;
  }
}

/**
  * @brief  Pop one frame from an RX FIFO and push it to the host over UART.
  * @param  hfdcan       FDCAN handle that raised the notification.
  * @param  rx_location  FDCAN_RX_FIFO0 or FDCAN_RX_FIFO1.
  * @note   Runs in interrupt context. A failed read is dropped instead of
  *         trapping in Error_Handler(), so one bad frame cannot take the
  *         bridge down.
  */
static void FDCAN_ForwardRxFrameToUart(FDCAN_HandleTypeDef *hfdcan, uint32_t rx_location)
{
  UartCanData d;

  if(HAL_FDCAN_GetRxMessage(hfdcan, rx_location, &RxHeader, RxData) != HAL_OK)
    return;

  d.magic_number = MAGIC_CAN_TO_HOST;
  d.frame_id     = RxHeader.Identifier;
  d.data_len     = FDCAN_DlcToLength(RxHeader.DataLength);
  memcpy(d.data, RxData, sizeof(d.data));  /* 8 is constant, this is not a bug */
  d.crc = crc16_calculate((uint8_t*)&d, sizeof(d) - sizeof(d.crc));

  HAL_UART_Transmit(&huart4, (uint8_t*)&d, sizeof(d), UART_TX_TIMEOUT_MS);
  HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
}

/**
  * @brief  Re-arm the single byte interrupt driven UART reception.
  * @note   If the peripheral is momentarily busy the retry is deferred to the
  *         task loop instead of being silently lost.
  */
static void UART_RearmReceive(void)
{
  if(HAL_UART_Receive_IT(&huart4, &uart_byte, 1) != HAL_OK)
    uart_rx_restart_pending = 1;
  else
    uart_rx_restart_pending = 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  circbuff_add_byte(&uart_cb, uart_byte);
  UART_RearmReceive();
  TIM16->CNT = 0;
  uart_timeout_flag = 0;
  uart_data_recv = 1;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{

}

/**
  * @brief  UART error callback.
  * @note   HAL aborts the ongoing interrupt driven reception when a parity,
  *         framing or noise error is detected. Without re-arming it here the
  *         host link stays dead until the next reset - which is what used to
  *         happen after a single line glitch or a hot-plugged FT232.
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if(huart->Instance != UART4)
    return;

  __HAL_UART_CLEAR_PEFLAG(huart);
  __HAL_UART_CLEAR_FEFLAG(huart);
  __HAL_UART_CLEAR_NEFLAG(huart);
  __HAL_UART_CLEAR_OREFLAG(huart);

  UART_RearmReceive();
}

/**
  * @brief  Rx FIFO 0 callback (standard IDs).
  */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) != 0)
    FDCAN_ForwardRxFrameToUart(hfdcan, FDCAN_RX_FIFO0);
}

/**
  * @brief  Rx FIFO 1 callback (extended IDs).
  */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) != 0)
    FDCAN_ForwardRxFrameToUart(hfdcan, FDCAN_RX_FIFO1);
}

void HAL_FDCAN_TxEventFifoCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t TxEventFifoITs)
{
  DBG_PRINTF("TX fifo");
}

void HAL_FDCAN_TxBufferCompleteCallback(FDCAN_HandleTypeDef *hfdcan, uint32_t BufferIndexes)
{
  DBG_PRINTF("complete");
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void const * argument)
{
  /* USER CODE BEGIN 5 */
  sFilterConfig.IdType = FDCAN_STANDARD_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_DUAL;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  sFilterConfig.FilterID1 = 0x1;
  sFilterConfig.FilterID2 = 0xFFF;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }

  sFilterConfig.IdType = FDCAN_EXTENDED_ID;
  sFilterConfig.FilterIndex = 1;
  sFilterConfig.FilterType = FDCAN_FILTER_DUAL;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  sFilterConfig.FilterID1 = 0xFFF;
  sFilterConfig.FilterID2 = 0x1FFFFFFF;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }
#if 0
  /* Configure extended ID reception filter to Rx FIFO 1 */
  sFilterConfig.IdType = FDCAN_EXTENDED_ID;
  sFilterConfig.FilterIndex = 0;
  sFilterConfig.FilterType = FDCAN_FILTER_RANGE_NO_EIDM;
  sFilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  sFilterConfig.FilterID1 = 0x1;
  sFilterConfig.FilterID2 = 0x2222222;
  if (HAL_FDCAN_ConfigFilter(&hfdcan1, &sFilterConfig) != HAL_OK)
  {
    Error_Handler();
  }
#endif
  /* Configure global filter:
     Filter all remote frames with STD and EXT ID
     Reject non matching frames with STD ID and EXT ID */
  if (HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO1, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO1) != HAL_OK)
  {
    Error_Handler();
  }


  /*##-2 Start FDCAN controller (continuous listening CAN bus) ##############*/
  if (HAL_FDCAN_Start(&hfdcan1) != HAL_OK)
  {
    Error_Handler();
  }

  /* Activate Rx FIFO 0 new message notification on both FDCAN instances */
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_NEW_MESSAGE/* | FDCAN_IT_TX_COMPLETE | FDCAN_IT_TX_FIFO_EMPTY*/, 0) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_NEW_MESSAGE/* | FDCAN_IT_TX_COMPLETE | FDCAN_IT_TX_FIFO_EMPTY*/, 1) != HAL_OK)
  {
    Error_Handler();
  }


  /* Infinite loop */
  for(;;)
  {
    /* A UART error interrupt may have left the receiver disarmed. */
    if(uart_rx_restart_pending)
      UART_RearmReceive();

    if(uart_timeout_flag && uart_data_recv)
    {
      DBG_PRINTF("uart timeout");

      uart_data_recv = 0;

      uint8_t b = 0;
      uint16_t cnt = 0;

      uint8_t buffer[UART_RX_FRAME_MAX];
      memset(buffer, 0, sizeof(buffer));

      /* Always drain the circular buffer, but never write past the frame
         buffer. Overlong bursts are counted and dropped instead of trapping
         in Error_Handler(), which used to hang the bridge until the watchdog
         fired. */
      while(circbuff_get_byte(&uart_cb, &b))
      {
        if(cnt < sizeof(buffer))
          buffer[cnt] = b;
        if(cnt < UINT16_MAX)
          cnt++;
      }

      if(cnt > sizeof(buffer))
        cnt = sizeof(buffer);

      if(cnt < sizeof(UartCanData))
      {
        DBG_PRINTF("short frame");
      }
      else if(buffer[3] == 0xAA && buffer[2] == 0xBB && buffer[1] == 0xCC && buffer[0] == 0xDD) /* Magic number matches */
      {
        UartCanData d;
        d.magic_number = MAGIC_HOST_TO_CAN;
        d.frame_id = (uint32_t)buffer[7] << 24 | (uint32_t)buffer[6] << 16 | (uint32_t)buffer[5] << 8 | (uint32_t)buffer[4];
        d.data_len = buffer[8];
        d.crc = (uint16_t)(buffer[18] << 8 | buffer[17]);
        memcpy(d.data, &buffer[9], sizeof(d.data));

        uint16_t crc = crc16_calculate((uint8_t*)&d, sizeof(d) - sizeof(d.crc));

        if(crc == d.crc)
        {
          if(d.data_len > sizeof(d.data))
          {
            DBG_PRINTF("invalid length");
          }
          else
          {
            /* Prepare Tx message Header */
            FDCAN_TxHeaderTypeDef TxHeader;
            TxHeader.Identifier = d.frame_id;
            TxHeader.IdType = d.frame_id > 0x7FF ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
            TxHeader.TxFrameType = FDCAN_DATA_FRAME;
            TxHeader.DataLength = FDCAN_LengthToDlc(d.data_len);
            TxHeader.ErrorStateIndicator = FDCAN_ESI_PASSIVE;
            TxHeader.BitRateSwitch = FDCAN_BRS_OFF;
            TxHeader.FDFormat = FDCAN_CLASSIC_CAN;
            TxHeader.TxEventFifoControl = FDCAN_STORE_TX_EVENTS;
            TxHeader.MessageMarker = 0x52;

            if (HAL_FDCAN_AddMessageToTxFifoQ(&hfdcan1, &TxHeader, d.data) != HAL_OK)
            {
              DBG_PRINTF("tx queue full");
            }

            if(d.frame_id > 0x7FF)
              DBG_PRINTF("big frame");

            /* Wait for the frame to leave the controller, but bounded: on a
               bus with no other node the transmission is never acknowledged
               and this used to spin forever without kicking the watchdog. */
            uint32_t tx_wait_start = HAL_GetTick();
            while(HAL_FDCAN_IsTxBufferMessagePending(&hfdcan1, d.frame_id > 0x7FF ? 1 : 0))
            {
              if((HAL_GetTick() - tx_wait_start) >= FDCAN_TX_PENDING_TIMEOUT_MS)
              {
                DBG_PRINTF("tx timeout");
                break;
              }
              HAL_IWDG_Refresh(&hiwdg);
            }
          }
        }
        else
        {
          DBG_PRINTF("invalid crc");
        }
      }
      else
      {
        DBG_PRINTF("invalid buffer");
      }
    }
    osDelay(1);
    HAL_IWDG_Refresh(&hiwdg);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM17 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM17) {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */
  else if(htim->Instance == TIM16)
  {
    if(uart_data_recv)
      uart_timeout_flag = 1;
  }
  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  while (1)
  {
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    HAL_GPIO_TogglePin(LED_OK_GPIO_Port, LED_OK_Pin);
    HAL_Delay(100);
    __disable_irq();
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
