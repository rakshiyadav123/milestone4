/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Milestone 4 - Emergency Stop using Binary Semaphore
  *                   STM32F401RE Carrier Board (FreeRTOS CMSIS-RTOS v2)
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"

/* USER CODE BEGIN Includes */
#include <stdio.h>
#include <string.h>
#include <stdint.h>
/* USER CODE END Includes */

/* USER CODE BEGIN PTD */
typedef struct
{
    uint16_t adc_raw;
    uint8_t  pot_pct;
    uint32_t timestamp_ms;
} SensorMsg_t;
/* USER CODE END PTD */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef  hadc1;
UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static osThreadId_t       heartbeatHandle;
static osThreadId_t       sensorHandle;
static osThreadId_t       telemetryAlarmHandle;
static osThreadId_t       emergencyHandle;

static osMessageQueueId_t sensorQueueHandle;
static osMutexId_t        uartMutexHandle;
static osSemaphoreId_t    estopSemHandle = NULL;

static volatile uint8_t   g_system_muted = 0;

static const osThreadAttr_t heartbeat_attr = {
    .name = "Heartbeat", .stack_size = 256 * 4, .priority = (osPriority_t)osPriorityLow
};
static const osThreadAttr_t sensor_attr = {
    .name = "SensorProd", .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityNormal
};
static const osThreadAttr_t telem_attr = {
    .name = "TelemCons", .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityAboveNormal
};
static const osThreadAttr_t emergency_attr = {
    .name = "Emergency", .stack_size = 512 * 4, .priority = (osPriority_t)osPriorityHigh
};
static const osMutexAttr_t uartMutex_attr = {
    .name = "uartMutex", .attr_bits = osMutexPrioInherit
};
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_USART2_UART_Init(void);
static void MX_ADC1_Init(void);

/* USER CODE BEGIN PFP */
void HeartbeatTask(void *argument);
void SensorProducerTask(void *argument);
void TelemetryAlarmTask(void *argument);
void EmergencyTask(void *argument);
void App_RTOS_Init(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* ---------------- Mutex-safe UART ---------------- */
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

/* ---------------- ADC read ---------------- */
static uint16_t Read_Pot_Raw(void)
{
    uint16_t val = 0;
    HAL_ADC_Start(&hadc1);
    if (HAL_ADC_PollForConversion(&hadc1, 10) == HAL_OK)
    {
        val = (uint16_t)HAL_ADC_GetValue(&hadc1);
    }
    HAL_ADC_Stop(&hadc1);
    return val;
}

/* ---------------- Heartbeat Task ---------------- */
void HeartbeatTask(void *argument)
{
    (void)argument;
    for (;;)
    {
        HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_1);   /* LED1 */
        osDelay(200);
    }
}

/* ---------------- Sensor Producer Task ---------------- */
void SensorProducerTask(void *argument)
{
    (void)argument;
    SensorMsg_t msg;
    for (;;)
    {
        msg.adc_raw      = Read_Pot_Raw();
        msg.pot_pct      = (uint8_t)(((uint32_t)msg.adc_raw * 100u) / 4095u);
        msg.timestamp_ms = osKernelGetTickCount();

        osMessageQueuePut(sensorQueueHandle, &msg, 0, 10);
        osDelay(250);
    }
}

/* ---------------- Telemetry + Alarm Task ---------------- */
void TelemetryAlarmTask(void *argument)
{
    (void)argument;
    SensorMsg_t rx;
    char buf[128];

    for (;;)
    {
        if (osMessageQueueGet(sensorQueueHandle, &rx, NULL, osWaitForever) == osOK)
        {
            uint32_t free_stk = osThreadGetStackSpace(telemetryAlarmHandle);

            snprintf(buf, sizeof(buf),
                     "[QUEUE RX t=%lu ms] ADC=%4u | Pot=%3u%% | StackFree=%lu B\r\n",
                     (unsigned long)rx.timestamp_ms, rx.adc_raw, rx.pot_pct,
                     (unsigned long)free_stk);
            UART_Print_Safe(buf);

            if ((rx.pot_pct > 70u) && (!g_system_muted))
            {
                UART_Print_Safe("[ALARM] Threshold > 70%! Pulsing Buzzer + RGB_RED...\r\n");
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_SET);    /* Buzzer ON  */
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_SET);    /* RGB_RED ON */
                osDelay(120);
                HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET);  /* Buzzer OFF */
                HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET);  /* RGB_RED OFF */
            }
        }
    }
}

/* ---------------- Emergency Task ---------------- */
void EmergencyTask(void *argument)
{
    (void)argument;
    uint32_t last_isr_tick = 0;

    for (;;)
    {
        if (osSemaphoreAcquire(estopSemHandle, osWaitForever) == osOK)
        {
            uint32_t now = osKernelGetTickCount();

            if ((now - last_isr_tick) >= 150u)   /* software debounce */
            {
                last_isr_tick = now;
                g_system_muted ^= 1u;

                if (g_system_muted)
                {
                    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, GPIO_PIN_RESET); /* Buzzer OFF */
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0, GPIO_PIN_RESET); /* RGB_RED OFF */
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_SET);   /* LED4 ON */
                    UART_Print_Safe("[E-STOP TASK] Semaphore Received! Outputs LOCKED SAFE.\r\n");
                }
                else
                {
                    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_1, GPIO_PIN_RESET); /* LED4 OFF */
                    UART_Print_Safe("[E-STOP TASK] System ARMED / Resumed.\r\n");
                }
            }
        }
    }
}

/* ---------------- RTOS object creation ---------------- */
void App_RTOS_Init(void)
{
    uartMutexHandle   = osMutexNew(&uartMutex_attr);
    estopSemHandle    = osSemaphoreNew(1, 0, NULL);   /* binary, starts empty */
    sensorQueueHandle = osMessageQueueNew(4, sizeof(SensorMsg_t), NULL);

    heartbeatHandle      = osThreadNew(HeartbeatTask,      NULL, &heartbeat_attr);
    sensorHandle         = osThreadNew(SensorProducerTask, NULL, &sensor_attr);
    telemetryAlarmHandle = osThreadNew(TelemetryAlarmTask, NULL, &telem_attr);
    emergencyHandle      = osThreadNew(EmergencyTask,      NULL, &emergency_attr);

    if ((uartMutexHandle == NULL) || (estopSemHandle == NULL) ||
        (sensorQueueHandle == NULL) || (heartbeatHandle == NULL) ||
        (sensorHandle == NULL) || (telemetryAlarmHandle == NULL) ||
        (emergencyHandle == NULL))
    {
        Error_Handler();   /* usually TOTAL_HEAP_SIZE too small */
    }
}
/* USER CODE END 0 */

/* ============================================================
   MAIN
   ============================================================ */
int main(void)
{
    HAL_Init();
    SystemClock_Config();

    MX_GPIO_Init();
    MX_USART2_UART_Init();
    MX_ADC1_Init();

    /* USER CODE BEGIN 2 */
    UART_Print_Safe("\r\n========================================\r\n");
    UART_Print_Safe(" STM32F401RE - MILESTONE 4\r\n");
    UART_Print_Safe(" Binary Semaphore + Emergency Stop\r\n");
    UART_Print_Safe(" Queue + Mutex + RTOS Tasks\r\n");
    UART_Print_Safe("========================================\r\n\r\n");
    /* USER CODE END 2 */

    osKernelInitialize();

    /* USER CODE BEGIN RTOS_THREADS */
    App_RTOS_Init();
    /* USER CODE END RTOS_THREADS */

    osKernelStart();

    while (1)
    {
    }
}

/* ============================================================
   SYSTEM CLOCK: HSI 16 MHz -> PLL -> 84 MHz
   ============================================================ */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI;
    RCC_OscInitStruct.PLL.PLLM            = 16;
    RCC_OscInitStruct.PLL.PLLN            = 336;
    RCC_OscInitStruct.PLL.PLLP            = RCC_PLLP_DIV4;
    RCC_OscInitStruct.PLL.PLLQ            = 7;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                       RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ============================================================
   ADC1 - PA0 (IN0)
   ============================================================ */
static void MX_ADC1_Init(void)
{
    ADC_ChannelConfTypeDef sConfig = {0};

    hadc1.Instance                   = ADC1;
    hadc1.Init.ClockPrescaler        = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution            = ADC_RESOLUTION_12B;
    hadc1.Init.ScanConvMode          = DISABLE;
    hadc1.Init.ContinuousConvMode    = DISABLE;
    hadc1.Init.DiscontinuousConvMode = DISABLE;
    hadc1.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc1.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
    hadc1.Init.DataAlign             = ADC_DATAALIGN_RIGHT;
    hadc1.Init.NbrOfConversion       = 1;
    hadc1.Init.DMAContinuousRequests = DISABLE;
    hadc1.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
    if (HAL_ADC_Init(&hadc1) != HAL_OK)
    {
        Error_Handler();
    }

    sConfig.Channel      = ADC_CHANNEL_0;
    sConfig.Rank         = 1;
    sConfig.SamplingTime = ADC_SAMPLETIME_84CYCLES;   /* more stable pot reading */
    if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ============================================================
   USART2 - 115200 8N1 (PA2/PA3)
   ============================================================ */
static void MX_USART2_UART_Init(void)
{
    huart2.Instance          = USART2;
    huart2.Init.BaudRate     = 115200;
    huart2.Init.WordLength   = UART_WORDLENGTH_8B;
    huart2.Init.StopBits     = UART_STOPBITS_1;
    huart2.Init.Parity       = UART_PARITY_NONE;
    huart2.Init.Mode         = UART_MODE_TX_RX;
    huart2.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart2.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart2) != HAL_OK)
    {
        Error_Handler();
    }
}

/* ============================================================
   GPIO
   PA0 = POT (analog)     PA1 = LED1      PA4 = BUZZER
   PC0 = RGB_RED          PC1 = LED4      PC13 = B1 (EXTI falling)
   ============================================================ */
static void MX_GPIO_Init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* All outputs LOW at boot -> buzzer silent */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_1 | GPIO_PIN_4, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_0 | GPIO_PIN_1, GPIO_PIN_RESET);

    /* PA0 analog */
    GPIO_InitStruct.Pin  = GPIO_PIN_0;
    GPIO_InitStruct.Mode = GPIO_MODE_ANALOG;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA1, PA4 outputs */
    GPIO_InitStruct.Pin   = GPIO_PIN_1 | GPIO_PIN_4;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PC0, PC1 outputs */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* PC13 B1 - EXTI falling edge (Nucleo has external pull-up) */
    GPIO_InitStruct.Pin  = GPIO_PIN_13;
    GPIO_InitStruct.Mode = GPIO_MODE_IT_FALLING;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* MUST be priority 5..15 because the ISR calls an RTOS function */
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

/* USER CODE BEGIN 4 */
/* EXTI callback: release binary semaphore and exit fast */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if ((GPIO_Pin == GPIO_PIN_13) && (estopSemHandle != NULL))
    {
        osSemaphoreRelease(estopSemHandle);
    }
}
/* USER CODE END 4 */

/* ============================================================
   HAL TIMEBASE (TIM11) - REQUIRED when SYS Timebase = TIM11
   Without this, HAL_GetTick() never advances.
   ============================================================ */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM11)
    {
        HAL_IncTick();
    }
}

/* ============================================================
   ERROR HANDLER
   ============================================================ */
void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif
