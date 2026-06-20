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
#include <string.h>
#include <stdlib.h>
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* TIM3 counter clock = 100 MHz timer clock / (PSC+1=1000) = 100 kHz.
   PWM frequency = TIM3_CNT_CLK / (ARR+1), so ARR = TIM3_CNT_CLK/freq - 1. */
#define TIM3_CNT_CLK    100000UL
#define RX_LINE_MAX     64
#define PWM_FREQ_MIN    2U      /* ARR fits 16-bit: max ARR+1 = 65536 -> >=1.53 Hz */
#define PWM_FREQ_MAX    1000U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
TIM_HandleTypeDef htim3;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
/* Interrupt-driven USART2 receive: one byte at a time into a line buffer. */
static volatile uint8_t  rx_byte;                 /* scratch for HAL_UART_Receive_IT */
static char              rx_line[RX_LINE_MAX];    /* line being assembled (ISR) */
static volatile uint16_t rx_idx;                  /* current length in rx_line */
static char              cmd_buf[RX_LINE_MAX];    /* completed line handed to main loop */
static volatile uint8_t  line_ready;              /* 1 = cmd_buf holds a command to process */

/* Current PWM state (both channels share these). */
static uint32_t pwm_duty = 50;   /* percent, matches generated CCR=1249/2500 */
static uint32_t pwm_freq = 40;   /* Hz, matches generated ARR=2499 */
static uint8_t  pwm_on   = 1;     /* PWM started in USER CODE 2 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM3_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void uart_print(const char *s);
static void apply_duty(int percent);
static void apply_freq(int hz);
static void process_command(char *cmd);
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
  MX_TIM3_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Start both PWM channels simultaneously */
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);

  /* Arm interrupt-driven receive of the first byte and greet the host. */
  HAL_UART_Receive_IT(&huart2, (uint8_t *)&rx_byte, 1);
  uart_print("PBM ready. cmds: on | off | duty <0-100> | freq <2-1000> | status\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    if (line_ready)
    {
      process_command(cmd_buf);
      line_ready = 0;          /* release cmd_buf for the next line */
    }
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_BYPASS;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 100;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 999;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 2499;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 1249;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim3, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */
  HAL_TIM_MspPostInit(&htim3);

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
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* Blocking transmit of a NUL-terminated string over USART2 (host link). */
static void uart_print(const char *s)
{
  HAL_UART_Transmit(&huart2, (uint8_t *)s, (uint16_t)strlen(s), HAL_MAX_DELAY);
}

/* Set duty cycle (percent) on both channels. CCR latches at next update event
   because output-compare preload is enabled, so no mid-pulse glitch. */
static void apply_duty(int percent)
{
  if (percent < 0)   percent = 0;
  if (percent > 100) percent = 100;
  pwm_duty = (uint32_t)percent;

  uint32_t arr = __HAL_TIM_GET_AUTORELOAD(&htim3);
  uint32_t ccr = ((arr + 1U) * pwm_duty) / 100U;   /* duty = CCR/(ARR+1) */
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, ccr);
  __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, ccr);
}

/* Set PWM frequency (Hz) by reprogramming ARR, then re-derive CCR so the
   duty percentage is preserved. ARR has auto-reload preload enabled. */
static void apply_freq(int hz)
{
  if (hz < (int)PWM_FREQ_MIN) hz = (int)PWM_FREQ_MIN;
  if (hz > (int)PWM_FREQ_MAX) hz = (int)PWM_FREQ_MAX;
  pwm_freq = (uint32_t)hz;

  uint32_t arr = (TIM3_CNT_CLK / pwm_freq) - 1U;
  __HAL_TIM_SET_AUTORELOAD(&htim3, arr);
  apply_duty((int)pwm_duty);   /* recompute CCR against the new ARR */
}

/* Parse and execute one command line (already NUL-terminated, no CR/LF). */
static void process_command(char *cmd)
{
  if (strcmp(cmd, "on") == 0)
  {
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    pwm_on = 1;
    uart_print("OK on\r\n");
  }
  else if (strcmp(cmd, "off") == 0)
  {
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Stop(&htim3, TIM_CHANNEL_2);
    pwm_on = 0;
    uart_print("OK off\r\n");
  }
  else if (strncmp(cmd, "duty", 4) == 0)
  {
    apply_duty(atoi(cmd + 4));
    uart_print("OK duty\r\n");
  }
  else if (strncmp(cmd, "freq", 4) == 0)
  {
    apply_freq(atoi(cmd + 4));
    uart_print("OK freq\r\n");
  }
  else if (strcmp(cmd, "status") == 0)
  {
    char buf[64];
    snprintf(buf, sizeof(buf), "duty=%lu%% freq=%luHz state=%s\r\n",
             (unsigned long)pwm_duty, (unsigned long)pwm_freq,
             pwm_on ? "on" : "off");
    uart_print(buf);
  }
  else
  {
    uart_print("ERR unknown\r\n");
  }
}

/* USART2 RX-complete callback: assemble a line, then re-arm for the next byte.
   Runs in interrupt context, so it only buffers and flags — parsing is done
   in the main loop. CR or LF terminates a line. */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    uint8_t c = rx_byte;

    if (c == '\r' || c == '\n')
    {
      if (rx_idx > 0U && !line_ready)
      {
        rx_line[rx_idx] = '\0';
        memcpy(cmd_buf, rx_line, (size_t)rx_idx + 1U);
        line_ready = 1;
      }
      rx_idx = 0;                       /* start a fresh line */
    }
    else if (rx_idx < (RX_LINE_MAX - 1U))
    {
      rx_line[rx_idx++] = (char)c;
    }
    /* else: line too long -> drop char, wait for terminator */

    HAL_UART_Receive_IT(&huart2, (uint8_t *)&rx_byte, 1);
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
