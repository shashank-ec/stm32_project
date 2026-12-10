/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Phase 4 Day 2 - Milestone 5: PS-XX FreeRTOS Migration
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef struct {
  uint16_t raw_sensor;      /* Replace/extend with your PS-XX sensor fields (e.g., temp, lux, RGB) */
  uint8_t  scaled_pct;
  uint32_t timestamp_ms;
} SensorPacket_t;
/* USER CODE END PTD */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;
UART_HandleTypeDef huart2;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* USER CODE BEGIN PV */
/* RTOS Task Handles */
static osThreadId_t safetyTaskHandle;
static osThreadId_t sensorTaskHandle;
static osThreadId_t controlTaskHandle;
static osThreadId_t uiTelemetryTaskHandle;

/* RTOS IPC Handles (Queue, Mutex, Binary Semaphore) */
static osMessageQueueId_t sensorQueueHandle;
static osMutexId_t        uartMutexHandle;
static osMutexId_t        busMutexHandle;    /* Optional: guard SPI1 TFT / I2C3 / Flash */
static osSemaphoreId_t    estopSemHandle;

/* Shared System State */
static volatile uint8_t g_safety_lockout = 0;
static volatile uint8_t g_alarm_active   = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);
void StartDefaultTask(void *argument);

/* USER CODE BEGIN PFP */
static const osThreadAttr_t safety_attr = {
  .name = "SafetyTask",    .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityHigh
};
static const osThreadAttr_t sensor_attr = {
  .name = "SensorTask",    .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityAboveNormal
};
static const osThreadAttr_t control_attr = {
  .name = "ControlTask",   .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityNormal
};
static const osThreadAttr_t ui_attr = {
  .name = "UiTelemTask",   .stack_size = 768 * 4, .priority = (osPriority_t)osPriorityLow
};

static const osMutexAttr_t uartMutex_attr = {
  .name = "uartMutex", .attr_bits = osMutexPrioInherit
};
static const osMutexAttr_t busMutex_attr = {
  .name = "busMutex",  .attr_bits = osMutexPrioInherit
};

void SafetyInterlockTask(void *argument);
void SensorAcquisitionTask(void *argument);
void ControlActuatorTask(void *argument);
void UiTelemetryTask(void *argument);
void App_RTOS_Init(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* Thread-safe UART helper protected by Priority-Inheritance Mutex */
static void UART_Print_Safe(const char *s)
{
  if ((osKernelGetState() == osKernelRunning) && (uartMutexHandle != NULL))
  {
    if (osMutexAcquire(uartMutexHandle, osWaitForever) == osOK)
    {
      HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), HAL_MAX_DELAY);
      osMutexRelease(uartMutexHandle);
    }
  }
  else
  {
    HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), HAL_MAX_DELAY);
  }
}

/* Replace with your PS-XX sensor read function (ADC / I2C / TCS3200 / Keypad) */
static SensorPacket_t Read_PS_Sensors(void)
{
  SensorPacket_t pkt;
  HAL_ADC_Start(&hadc1);
  HAL_ADC_PollForConversion(&hadc1, 10);
  pkt.raw_sensor   = (uint16_t)HAL_ADC_GetValue(&hadc1);
  HAL_ADC_Stop(&hadc1);

  pkt.scaled_pct   = (uint8_t)(((uint32_t)pkt.raw_sensor * 100u) / 4095u);
  pkt.timestamp_ms = osKernelGetTickCount();
  return pkt;
}

/* 1. HIGH-PRIORITY SAFETY / E-STOP TASK (Woken in microseconds by EXTI Semaphore) */
void SafetyInterlockTask(void *argument)
{
  uint32_t last_isr_tick = 0;
  for (;;)
  {
    if (osSemaphoreAcquire(estopSemHandle, osWaitForever) == osOK)
    {
      uint32_t now = osKernelGetTickCount();
      if ((now - last_isr_tick) >= 150u) /* 150 ms software debounce */
      {
        last_isr_tick = now;
        g_safety_lockout ^= 1u;

        if (g_safety_lockout)
        {
          /* Immediately cut actuators/relays/buzzer to fail-safe state */
          HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET); /* Buzzer OFF */
          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET); /* RGB_RED OFF */
          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);   /* LED4 ON = Lockout */
          g_alarm_active = 0;
          UART_Print_Safe("[SAFETY] EXTI Triggered! Actuators LOCKED SAFE.\r\n");
        }
        else
        {
          HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET); /* LED4 OFF */
          UART_Print_Safe("[SAFETY] System ARMED / Resumed.\r\n");
        }
      }
    }
  }
}

/* 2. PERIODIC SENSOR ACQUISITION TASK (Drift-free 100 ms / 10 Hz sampling) */
void SensorAcquisitionTask(void *argument)
{
  uint32_t tick = osKernelGetTickCount();
  SensorPacket_t pkt;

  for (;;)
  {
    pkt = Read_PS_Sensors();
    osMessageQueuePut(sensorQueueHandle, &pkt, 0, 0);

    tick += 100u; /* Exact 100 ms period */
    osDelayUntil(tick);
  }
}

/* 3. CONTROL & ACTUATOR TASK (Processes Queue data + runs non-blocking alarms/relays) */
void ControlActuatorTask(void *argument)
{
  SensorPacket_t rx;

  for (;;)
  {
    if (osMessageQueueGet(sensorQueueHandle, &rx, NULL, osWaitForever) == osOK)
    {
      /* Replace threshold logic below with your PS-XX control / hysteresis / relay rules */
      if ((rx.scaled_pct > 70u) && (!g_safety_lockout))
      {
        g_alarm_active = 1;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);   /* Buzzer / Relay ON */
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);   /* RGB_RED ON */
        osDelay(100);                                         /* Non-blocking yield */
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
      }
      else
      {
        g_alarm_active = 0;
        HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);
      }
    }
  }
}

/* 4. UI DISPLAY & TELEMETRY TASK (Low priority: TFT updates + stack watermark logs) */
void UiTelemetryTask(void *argument)
{
  char buf[160];

  for (;;)
  {
    /* Toggle Heartbeat LED1 (PA1) to prove UI loop never freezes */
    HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);

    /* Guard shared SPI1 TFT / I2C3 bus if used by multiple tasks */
    if (osMutexAcquire(busMutexHandle, 50) == osOK)
    {
      /* Insert your PS-XX ST7735 TFT / TM1637 display refresh calls here */
      osMutexRelease(busMutexHandle);
    }

    /* Audit live stack watermarks across all 4 tasks (Milestone 5 Deliverable #3) */
    snprintf(buf, sizeof(buf),
             "[PS-XX RTOS t=%lu ms] Lockout=%u Alarm=%u | FreeStack(B): Safe=%lu Sens=%lu Ctrl=%lu UI=%lu\r\n",
             (unsigned long)osKernelGetTickCount(),
             g_safety_lockout,
             g_alarm_active,
             (unsigned long)osThreadGetStackSpace(safetyTaskHandle),
             (unsigned long)osThreadGetStackSpace(sensorTaskHandle),
             (unsigned long)osThreadGetStackSpace(controlTaskHandle),
             (unsigned long)osThreadGetStackSpace(uiTelemetryTaskHandle));
    UART_Print_Safe(buf);

    osDelay(500);
  }
}

void App_RTOS_Init(void)
{
  uartMutexHandle   = osMutexNew(&uartMutex_attr);
  busMutexHandle    = osMutexNew(&busMutex_attr);
  estopSemHandle    = osSemaphoreNew(1, 0, NULL);
  sensorQueueHandle = osMessageQueueNew(8, sizeof(SensorPacket_t), NULL);

  safetyTaskHandle      = osThreadNew(SafetyInterlockTask,   NULL, &safety_attr);
  sensorTaskHandle      = osThreadNew(SensorAcquisitionTask, NULL, &sensor_attr);
  controlTaskHandle     = osThreadNew(ControlActuatorTask,   NULL, &control_attr);
  uiTelemetryTaskHandle = osThreadNew(UiTelemetryTask,       NULL, &ui_attr);
}
/* USER CODE END 0 */

int main(void)
{
  HAL_Init();
  SystemClock_Config();

  MX_GPIO_Init();
  MX_USART2_UART_Init();
  MX_ADC1_Init();

  /* USER CODE BEGIN 2 */
  UART_Print_Safe("\r\n========================================================\r\n");
  UART_Print_Safe(" TCE PHASE 4 DAY 2 - MILESTONE 5: PS-XX FREERTOS SYSTEM \r\n");
  UART_Print_Safe("========================================================\r\n\r\n");
  /* USER CODE END 2 */

  osKernelInitialize();

  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  App_RTOS_Init();
  /* USER CODE END RTOS_THREADS */

  osKernelStart();

  while (1)
  {
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 336;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{
  ADC_ChannelConfTypeDef sConfig = {0};

  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.ScanConvMode = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = 1;
  sConfig.SamplingTime = ADC_SAMPLETIME_3CYCLES;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 115200;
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
}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOC, RGB_LED_Pin|LED4_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOA, LED1_Pin|BUZZER_Pin|LD2_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : PC13 */
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : RGB_LED_Pin LED4_Pin */
  GPIO_InitStruct.Pin = RGB_LED_Pin|LED4_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /*Configure GPIO pins : LED1_Pin BUZZER_Pin LD2_Pin */
  GPIO_InitStruct.Pin = LED1_Pin|BUZZER_Pin|LD2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  /* EXTI interrupt init*/
  HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* USER CODE BEGIN 4 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  /* Update GPIO_PIN_13 to match your PS-XX EXTI pin (e.g., PB8, PC8, PC5) */
  if ((GPIO_Pin == GPIO_PIN_13) && (estopSemHandle != NULL))
  {
    osSemaphoreRelease(estopSemHandle);
  }
}
/* USER CODE END 4 */

void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
  for (;;)
  {
    osDelay(1000);
  }
  /* USER CODE END 5 */
}

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called when TIM11 interrupt took place, inside
  *         HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  *         a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM11)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
