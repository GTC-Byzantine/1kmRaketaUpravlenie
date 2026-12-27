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
#include "FreeRTOS.h"
#include "task.h"
#include "acquisition_app.h"
#include "acquisition_config.h"
#include "gps_m9n.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

I2S_HandleTypeDef hi2s2;
DMA_HandleTypeDef hdma_spi2_rx;

SD_HandleTypeDef hsd;

TIM_HandleTypeDef htim2;

UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;

/* USER CODE BEGIN PV */
/* Bit 0..5: IMU, MAG, MS5607, LPS28, MIC, GPS communication failure flags. */
static volatile uint8_t selftest_failed_mask = 0U;
static volatile bool selftest_done = false;
#if SELFTEST_REPEAT_ALARM_MS > 0U
static uint32_t selftest_last_alarm_ms = 0U;
#endif

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_DMA_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_I2S2_Init(void);
static void MX_SDIO_SD_Init(void);
static void MX_USART1_UART_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_USART3_UART_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */
static void Buzzer_Set(bool on);
static uint8_t SelfTest_RunAndReport(void);
static void TelemetryTask_Entry(void *argument);
static void ControlTask_Entry(void *argument);
static void UserControl_Init(void);
static void UserControl_Loop(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void Buzzer_Set(bool on)
{
  const GPIO_PinState active = BUZZER_ACTIVE_HIGH ? GPIO_PIN_SET : GPIO_PIN_RESET;
  const GPIO_PinState idle   = BUZZER_ACTIVE_HIGH ? GPIO_PIN_RESET : GPIO_PIN_SET;
  HAL_GPIO_WritePin(BUZZER_GPIO_Port, BUZZER_Pin, on ? active : idle);
}

/* Keep polling sensors, GPS, audio, and LoRa during buzzer delays, yielding to RTOS. */
static void SelfTest_WaitPoll(uint32_t duration_ms)
{
  const uint32_t start = HAL_GetTick();
  while (HAL_GetTick() - start < duration_ms) {
    Acquisition_Poll();
    vTaskDelay(pdMS_TO_TICKS(TELEMETRY_POLL_SLEEP_MS));
  }
}

static void SelfTest_Beep(uint32_t on_ms, uint32_t off_ms)
{
  if (on_ms > 0U) {
    Buzzer_Set(true);
    SelfTest_WaitPoll(on_ms);
  }
  Buzzer_Set(false);
  if (off_ms > 0U) {
    SelfTest_WaitPoll(off_ms);
  }
}

static void SelfTest_ReportItemFail(uint8_t item_number)
{
  /* 1 long alarm (400 ms) + N short beeps (N = 1..6 sensor index). */
  SelfTest_Beep(400U, 180U);
  for (uint8_t i = 0U; i < item_number; ++i) {
    SelfTest_Beep(90U, (i + 1U < item_number) ? 110U : 800U);
  }
}

/*
 * Active-buzzer power-on self-test (PA5, DC ON/OFF):
 *   Check order:
 *     1: ICM-45686 IMU (I2C2)
 *     2: MMC5983MA Magnetometer (I2C1)
 *     3: MS5607 / GY-63 Barometer (I2C1)
 *     4: LPS28DFW / MKI225A Barometer (I2C2)
 *     5: INMP441 Microphone I2S2 DMA
 *     6: NEO-M9N GPS (USART1 NMEA link / position fix)
 *   Item tones:
 *     - Pass          : 1 short beep (80 ms)
 *     - GPS link OK, waiting for satellite fix (item 6 only): 2 short beeps (80 ms x2)
 *     - Fail          : 1 long beep (400 ms) + N short beeps (N = item 1..6)
 *   Final summary tone:
 *     - All passed    : 2 medium-long beeps (250 ms x2)
 *     - Any failed    : 3 rapid warning beeps (120 ms x3)
 */
static uint8_t SelfTest_RunAndReport(void)
{
  static const uint16_t check_masks[5] = {
    SENSOR_IMU,
    SENSOR_MAG,
    SENSOR_MS5607,
    SENSOR_LPS28,
    SENSOR_MIC
  };
  SensorSnapshot_t snap = {0};
  GPS_Diagnostics_t gps_diag = {0};
  uint8_t failed = 0U;

  /* Startup chime + warmup sampling window */
  SelfTest_Beep(100U, 200U);
  SelfTest_WaitPoll(SELFTEST_WARMUP_MS);

  /* Items 1..5: IMU, MAG, MS5607, LPS28DFW, INMP441 */
  for (uint8_t i = 0U; i < 5U; ++i) {
    if (!SensorManager_GetSnapshot(&snap)) {
      snap.valid = 0U;
    }
    if ((snap.valid & check_masks[i]) != 0U) {
      SelfTest_Beep(80U, 700U);
    } else {
      failed |= (uint8_t)(1U << i);
      SelfTest_ReportItemFail((uint8_t)(i + 1U));
    }
  }

  /* Item 6: NEO-M9N GPS (distinguishes indoor no-fix from UART disconnect) */
  if (!SensorManager_GetSnapshot(&snap)) {
    snap.valid = 0U;
  }
  GPS_GetDiagnostics(&gps_diag);
  if ((snap.valid & SENSOR_GPS_POSITION) != 0U) {
    SelfTest_Beep(80U, 700U);
  } else if (gps_diag.nmea_sentences > 0U) {
    /* UART NMEA stream healthy, just waiting for outdoor satellite lock. */
    SelfTest_Beep(80U, 120U);
    SelfTest_Beep(80U, 700U);
  } else {
    failed |= (uint8_t)(1U << 5);
    SelfTest_ReportItemFail(6U);
  }

  /* Pause before summary tone */
  SelfTest_WaitPoll(200U);
  if (failed == 0U) {
    SelfTest_Beep(250U, 150U);
    SelfTest_Beep(250U, 0U);
  } else {
    SelfTest_Beep(120U, 100U);
    SelfTest_Beep(120U, 100U);
    SelfTest_Beep(120U, 0U);
  }
  Buzzer_Set(false);
  return failed;
}

/*
 * ============================================================================
 *  后续同学控制代码编写区（运行于独立 FreeRTOS ControlTask，优先级 2）
 *  后台 TelemetryTask（优先级 3）会按 2 ms 节拍自动抢占调度：
 *    - 无论在此处写 vTaskDelay(6000)、HAL_Delay(6000)、重负载运算甚至阻塞循环，
 *      传感器采集、50 Hz SD 黑匣子记录与 1 Hz LoRa 遥测回传都不会中断！
 * ============================================================================
 */
static void UserControl_Init(void)
{
  /*
   * 舵机 PWM 启动示例（TIM2 已在 .ioc 配为 50 Hz, 1 us/tick, 默认未输出）：
   *   HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);            // PA0 左舵机
   *   HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);            // PA1 右舵机
   *   __HAL_TIM_SET_COMPARE(&htim2, TIM_CHANNEL_1, 1500);  // 1500 us 回中
   *
   * 如需检查上电自检结果：
   *   if (selftest_failed_mask != 0U) { ... }
   */
}

static void UserControl_Loop(void)
{
  SensorSnapshot_t snap;
  if (SensorManager_GetSnapshot(&snap)) {
    /*
     * 在此编写舵机控制律、起飞判定与火工品时序（支持直接使用 vTaskDelay 或 HAL_Delay）：
     *   if ((snap.valid & SENSOR_IMU) != 0U) {
     *     float az_g = snap.accel_mg[2] * 0.001f;
     *     ...
     *   }
     */
    (void)snap;
  }
  vTaskDelay(pdMS_TO_TICKS(20U)); /* 默认 50 Hz 控制节拍，可按需修改 */
}

/* High-priority background task: owns I2C1/2, GPS, LoRa, I2S2, SDIO, PE2. */
static void TelemetryTask_Entry(void *argument)
{
  (void)argument;
  Acquisition_Init(&hi2c1, &hi2c2, &huart1, &huart2, &hi2s2, &hsd);
  selftest_failed_mask = SelfTest_RunAndReport();
  selftest_done = true;
#if SELFTEST_REPEAT_ALARM_MS > 0U
  selftest_last_alarm_ms = HAL_GetTick();
#endif

  for (;;) {
    Acquisition_Poll();
#if SELFTEST_REPEAT_ALARM_MS > 0U
    if (selftest_failed_mask != 0U &&
        HAL_GetTick() - selftest_last_alarm_ms >= SELFTEST_REPEAT_ALARM_MS) {
      selftest_last_alarm_ms = HAL_GetTick();
      SelfTest_Beep(100U, 0U);
    }
#endif
    vTaskDelay(pdMS_TO_TICKS(TELEMETRY_POLL_SLEEP_MS));
  }
}

/* Isolated foreground task for user flight-control code. */
static void ControlTask_Entry(void *argument)
{
  (void)argument;
  while (!selftest_done) {
    vTaskDelay(pdMS_TO_TICKS(20U));
  }
  UserControl_Init();
  for (;;) {
    UserControl_Loop();
  }
}

/*
 * RTOS-aware HAL_Delay override:
 *   - Once FreeRTOS is running (and outside ISR), yields CPU via vTaskDelay
 *     with +1 tick margin so sensor delays (e.g. MS5607 3 ms) stay >= Delay ms
 *     and accidental HAL_Delay(6000) in ControlTask never wastes CPU.
 *   - Before scheduler start or inside ISR, falls back to TIM6 HAL_GetTick().
 */
void HAL_Delay(uint32_t Delay)
{
  if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING && (__get_IPSR() == 0U)) {
    if (Delay > 0U) {
      vTaskDelay(pdMS_TO_TICKS(Delay) + 1U);
    }
    return;
  }
  uint32_t tickstart = HAL_GetTick();
  uint32_t wait = Delay;
  if (wait < HAL_MAX_DELAY) {
    wait += (uint32_t)uwTickFreq;
  }
  while ((HAL_GetTick() - tickstart) < wait) {
  }
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  /* Fail-safe: force pyro lines LOW and sound steady buzzer alert. */
  HAL_GPIO_WritePin(GPIOA, PYRO1_Pin | PYRO2_Pin, GPIO_PIN_RESET);
  Buzzer_Set(true);
  for (;;) {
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
  MX_DMA_Init();
  MX_I2C1_Init();
  MX_I2C2_Init();
  MX_I2S2_Init();
  MX_SDIO_SD_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */
  if (xTaskCreate(TelemetryTask_Entry, "Telemetry",
                  TELEMETRY_TASK_STACK_WORDS, NULL,
                  TELEMETRY_TASK_PRIO, NULL) != pdPASS) {
    Error_Handler();
  }
  if (xTaskCreate(ControlTask_Entry, "Control",
                  CONTROL_TASK_STACK_WORDS, NULL,
                  CONTROL_TASK_PRIO, NULL) != pdPASS) {
    Error_Handler();
  }

  /* Start FreeRTOS preemptive scheduler (never returns on success). */
  vTaskStartScheduler();

  /* USER CODE END 2 */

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 100000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief I2S2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2S2_Init(void)
{

  /* USER CODE BEGIN I2S2_Init 0 */

  /* USER CODE END I2S2_Init 0 */

  /* USER CODE BEGIN I2S2_Init 1 */

  /* USER CODE END I2S2_Init 1 */
  hi2s2.Instance = SPI2;
  hi2s2.Init.Mode = I2S_MODE_MASTER_RX;
  hi2s2.Init.Standard = I2S_STANDARD_PHILIPS;
  hi2s2.Init.DataFormat = I2S_DATAFORMAT_24B;
  hi2s2.Init.MCLKOutput = I2S_MCLKOUTPUT_DISABLE;
  hi2s2.Init.AudioFreq = I2S_AUDIOFREQ_16K;
  hi2s2.Init.CPOL = I2S_CPOL_LOW;
  hi2s2.Init.ClockSource = I2S_CLOCK_PLL;
  hi2s2.Init.FullDuplexMode = I2S_FULLDUPLEXMODE_DISABLE;
  if (HAL_I2S_Init(&hi2s2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2S2_Init 2 */

  /* USER CODE END I2S2_Init 2 */

}

/**
  * @brief SDIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_SDIO_SD_Init(void)
{

  /* USER CODE BEGIN SDIO_Init 0 */
  /* A removable card is probed by FatFs on demand, not at boot. */
  return;

  /* USER CODE END SDIO_Init 0 */

  /* USER CODE BEGIN SDIO_Init 1 */

  /* USER CODE END SDIO_Init 1 */
  hsd.Instance = SDIO;
  hsd.Init.ClockEdge = SDIO_CLOCK_EDGE_RISING;
  hsd.Init.ClockBypass = SDIO_CLOCK_BYPASS_DISABLE;
  hsd.Init.ClockPowerSave = SDIO_CLOCK_POWER_SAVE_DISABLE;
  hsd.Init.BusWide = SDIO_BUS_WIDE_1B;
  hsd.Init.HardwareFlowControl = SDIO_HARDWARE_FLOW_CONTROL_DISABLE;
  hsd.Init.ClockDiv = 2;
  if (HAL_SD_Init(&hsd) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_SD_ConfigWideBusOperation(&hsd, SDIO_BUS_WIDE_4B) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN SDIO_Init 2 */

  /* USER CODE END SDIO_Init 2 */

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
  huart1.Init.BaudRate = 38400;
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
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

}

/**
  * @brief USART3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}

/**
  * Enable DMA controller clock
  */
static void MX_DMA_Init(void)
{

  /* DMA controller clock enable */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* DMA interrupt init (prio >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY) */
  /* DMA1_Stream3_IRQn interrupt configuration */
  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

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
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, BUZZER_Pin|PYRO1_Pin|PYRO2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LORA_MD0_GPIO_Port, LORA_MD0_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : BUZZER_Pin */
  GPIO_InitStruct.Pin = BUZZER_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BUZZER_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : PYRO1_Pin PYRO2_Pin */
  GPIO_InitStruct.Pin = PYRO1_Pin|PYRO2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /*Configure GPIO pin : LORA_MD0_Pin */
  GPIO_InitStruct.Pin = LORA_MD0_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LORA_MD0_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LORA_AUX_Pin */
  GPIO_InitStruct.Pin = LORA_AUX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(LORA_AUX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : RECORD_SW_Pin */
  GPIO_InitStruct.Pin = RECORD_SW_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(RECORD_SW_GPIO_Port, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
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

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 84-1;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 20000-1;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */
  HAL_TIM_MspPostInit(&htim2);

}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM6) {
    HAL_IncTick();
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
  while (1)
  {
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
