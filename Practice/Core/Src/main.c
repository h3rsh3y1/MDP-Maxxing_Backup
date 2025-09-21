/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "oled.h"
#include <math.h>  // for fabsf
#include "motor.h"
#include "pid.h"
#include "gyro.h"
#include "servo.h"
#include "movement.h"
#include <stdlib.h>  // abs()
#include <stdio.h>   // snprintf(), sprintf(

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdbool.h>
#include <string.h>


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
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim2;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;
TIM_HandleTypeDef htim8;
TIM_HandleTypeDef htim9;

UART_HandleTypeDef huart3;

/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for MotorTask */
osThreadId_t MotorTaskHandle;
const osThreadAttr_t MotorTask_attributes = {
  .name = "MotorTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for EncoderTask */
osThreadId_t EncoderTaskHandle;
const osThreadAttr_t EncoderTask_attributes = {
  .name = "EncoderTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for GyroscopeTask */
osThreadId_t GyroscopeTaskHandle;
const osThreadAttr_t GyroscopeTask_attributes = {
  .name = "GyroscopeTask",
  .stack_size = 2048,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for RPITask */
osThreadId_t RPITaskHandle;
const osThreadAttr_t RPITask_attributes = {
  .name = "RPITask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* USER CODE BEGIN PV */
volatile int8_t MOTOR_DIR_A = -1;   // Left motor (A)
volatile int8_t MOTOR_DIR_B = -1;   // Right motor (B)
static uint16_t _raw2_prev = 0, _raw3_prev = 0;

volatile int8_t ENC_DIR_L = +1;     // Left encoder sign
volatile int8_t ENC_DIR_R = -1;     // Right encoder sign
int16_t delta16(uint16_t now, uint16_t prev) {
    return (int16_t)(now - prev);  // auto-wrap in two's complement
}
volatile uint8_t ICM_addr   = 0;    // 0x68 or 0x69
static   float    _gyro_bias_lsb = 0.0f;/* bias in LSB */
volatile float    yaw_rate_dps = 0.0f;  // filtered yaw rate
volatile uint8_t  gyro_ready = 0;       // set to 1 after bias calibration
static   uint32_t _gyro_last_ms = 0;
static const float GYRO_SENS_LSB_PER_DPS = 131.0f;
static const float GYRO_LP_ALPHA = 0.67f;  // 0.1–0.2 is fine
static uint8_t ICM_whoami = 0;    // expect 0xEA
static int straightCorrection = 0;
volatile uint16_t servo_duty;


/* RX circular buffer + indices exactly like the reference */
#define RX_BUFFER_SIZE 256
volatile uint8_t  rxBuffer[RX_BUFFER_SIZE];
volatile uint16_t writeIndex = 0;
volatile uint16_t readIndex  = 0;
volatile uint8_t  receivedByte;
volatile int       e_brake = 0;
volatile int       times_acceptable = 0;
volatile int32_t   leftTarget = 0, rightTarget = 0;
volatile int32_t   leftEncoderVal = 0, rightEncoderVal = 0;
volatile float     target_angle_deg = 0.0f;
volatile float     yaw_angle_deg = 0.0f;
int                pwmL_pct = 0, pwmR_pct = 0;
volatile int turning = 0;
static inline void ack(const char* s);
/* Command framing & simple field layout — same symbols & indices */
#define COMMAND_START_BYTE   '<'
#define COMMAND_END_BYTE     '>'
#define COMMAND_KEY_INDEX    0
#define DIRECTION_INDEX      1
#define MAGNITUDE_INDEX      2
#define MAGNITUDE_SIZE       3
#define COMMAND_MAX_SIZE     16
#define COMMAND_TIMEOUT_MS   10000


/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_TIM4_Init(void);
static void MX_TIM9_Init(void);
static void MX_TIM2_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM8_Init(void);
static void MX_I2C2_Init(void);
static void MX_USART3_UART_Init(void);
void StartDefaultTask(void *argument);
void motors(void *argument);
void encoder_task(void *argument);
void gyro_task(void *argument);
void rpi_task(void *argument);

/* USER CODE BEGIN PFP */
static inline int clampi(int v, int lo, int hi){ return v<lo?lo:(v>hi?hi:v); }

void ProcessCommand(uint8_t *cmd, uint16_t length);
bool ValidateCommand(uint8_t *cmd, uint16_t length);
int  ParseMagnitude(uint8_t *data);
void SendAcknowledgment(void);


extern int finishCheck(void);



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
  MX_TIM4_Init();
  MX_TIM9_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM8_Init();
  MX_I2C2_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3); // PB8
  HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_4); // PB9
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_3, 0);
  __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_4, 0);


  HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_1); // PE5
  HAL_TIM_PWM_Start(&htim9, TIM_CHANNEL_2); // PE6
  __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_1, 0);
  __HAL_TIM_SET_COMPARE(&htim9, TIM_CHANNEL_2, 0);
  HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);    // <— start servo timer
  __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, SERVO_CENTER);  // center servo
  OLED_Init();
  OLED_Clear();
  OLED_Display_On();

  HAL_UART_Receive_IT(&huart3, &receivedByte, 1);
  /* USER CODE END 2 */

  /* Init scheduler */

  osKernelInitialize();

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
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of MotorTask */
  MotorTaskHandle = osThreadNew(motors, NULL, &MotorTask_attributes);

  /* creation of EncoderTask */
  EncoderTaskHandle = osThreadNew(encoder_task, NULL, &EncoderTask_attributes);

  /* creation of GyroscopeTask */
  GyroscopeTaskHandle = osThreadNew(gyro_task, NULL, &GyroscopeTask_attributes);

  /* creation of RPITask */
 RPITaskHandle = osThreadNew(rpi_task, NULL, &RPITask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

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
  hi2c2.Init.ClockSpeed = 400000;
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
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 65535;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim2, &sConfig) != HAL_OK)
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
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 10;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 10;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 719;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim4) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim4, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */
  HAL_TIM_MspPostInit(&htim4);

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 160;
  htim8.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim8.Init.Period = 65535;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief TIM9 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM9_Init(void)
{

  /* USER CODE BEGIN TIM9_Init 0 */

  /* USER CODE END TIM9_Init 0 */

  TIM_OC_InitTypeDef sConfigOC = {0};

  /* USER CODE BEGIN TIM9_Init 1 */

  /* USER CODE END TIM9_Init 1 */
  htim9.Instance = TIM9;
  htim9.Init.Prescaler = 0;
  htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim9.Init.Period = 719;
  htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim9) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM9_Init 2 */

  /* USER CODE END TIM9_Init 2 */
  HAL_TIM_MspPostInit(&htim9);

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
  __HAL_RCC_GPIOE_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LED3_GPIO_Port, LED3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(GPIOD, OLED_DC_Pin|OLED_RST_Pin|OLED_SDA_Pin|OLED_SCL_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : LED3_Pin */
  GPIO_InitStruct.Pin = LED3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pins : OLED_DC_Pin OLED_RST_Pin OLED_SDA_Pin OLED_SCL_Pin */
  GPIO_InitStruct.Pin = OLED_DC_Pin|OLED_RST_Pin|OLED_SDA_Pin|OLED_SCL_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  GPIO_InitStruct.Pin = GPIO_PIN_8 | GPIO_PIN_9;     // PB8, PB9
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;            // Alternate Function, push-pull
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM4;         // <-- AF2 selects TIM4 on these pins
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_5 | GPIO_PIN_6;     // PE5, PE6
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;            // Alternate Function, push-pull
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF3_TIM9;         // <-- AF2 selects TIM4 on these pins
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* TIM2 CH1 = PA15 (AF1), TIM2 CH2 = PB3 (AF1) */
  GPIO_InitStruct.Pin = GPIO_PIN_15;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;              // pull-up avoids floating
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

  GPIO_InitStruct.Pin = GPIO_PIN_3;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* TIM3 CH1 = PB4 (AF2), TIM3 CH2 = PB5 (AF2) */
  GPIO_InitStruct.Pin = GPIO_PIN_4 | GPIO_PIN_5;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_PULLUP;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* I2C2: PB10=SCL, PB11=SDA (AF4, open-drain, pull-up) */

  GPIO_InitStruct.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
  GPIO_InitStruct.Mode      = GPIO_MODE_AF_OD;
  GPIO_InitStruct.Pull      = GPIO_PULLUP;         // external pullups exist; keep internal PU too
  GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF4_I2C2;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);


  GPIO_InitStruct.Pin  = USER_PB_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_IT_RISING;     // use RISING if the button pulls PA0 to 3V3 when pressed
  GPIO_InitStruct.Pull = GPIO_PULLDOWN;           // pull-down so idle is 0
  HAL_GPIO_Init(USER_PB_GPIO_Port, &GPIO_InitStruct);
  HAL_NVIC_SetPriority(USER_PB_EXTI_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(USER_PB_EXTI_IRQn);
  /* USER CODE END MX_GPIO_Init_2 */
}
/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART3)
  {
    /* optional echo back to Pi — keep behavior from reference */
    HAL_UART_Transmit(&huart3, &receivedByte, 1, 10);

    /* push byte into circular buffer (drop if full) */
    uint16_t nextWriteIndex = (uint16_t)((writeIndex + 1U) % RX_BUFFER_SIZE);
    if (nextWriteIndex != readIndex) {
      rxBuffer[writeIndex] = receivedByte;
      writeIndex = nextWriteIndex;
    }

    /* re-arm for next byte */
    HAL_UART_Receive_IT(&huart3, &receivedByte, 1);
  }
}

bool ValidateCommand(uint8_t *cmd, uint16_t length)
{
  if (length < 1) return false;
  return (cmd[length - 1] == COMMAND_END_BYTE);
}

int ParseMagnitude(uint8_t *data)
{
  if (data[0] < '0' || data[0] > '9' || data[1] < '0' || data[1] > '9') return -1;
  return (data[0]-'0')*10 + (data[1]-'0');
}

void SendAcknowledgment(void)
{
  const uint8_t ack[] = "DONE!";
  HAL_UART_Transmit(&huart3, (uint8_t*)ack, sizeof(ack) - 1U, HAL_MAX_DELAY);
}
void ProcessCommand(uint8_t *cmd, uint16_t length)
{
  /* Your state machine keeps '>' as the last byte.
     So the usable token length is (length - 1). */
  if (length < 2) return;               /* need at least '>' */
  uint16_t n = length - 1;              /* strip the final '>' from consideration */

  /* Convenience views */
  #define C(i)   ((char)cmd[(i)])

  /* --- FWxx / BWxx --- */
  if (n == 4 && C(2) >= '0' && C(2) <= '9' && C(3) >= '0' && C(3) <= '9') {
      if (C(0)=='F' && C(1)=='W') {
          int units = ParseMagnitude((uint8_t*)&cmd[2]);  /* 0..99 units */
          if (units >= 0) {
              /* +units = forward; you can scale to cm if your motion expects it */
              moveCarStraight((double)units);
              finishCheck();
              ack("FW");
              return;
          }
      } else if (C(0)=='B' && C(1)=='W') {
          int units = ParseMagnitude((uint8_t*)&cmd[2]);
          if (units >= 0) {
              /* -units = backward */
              moveCarStraight((double)(-units));
              finishCheck();
              ack("BW");
              return;
          }
      }
  }

  /* --- FL00 / FR00 / BL00 / BR00  (always '00') --- */
  if (n == 4 && C(2)=='0' && C(3)=='0') {
      /* We map Left/Right to ±90° turn primitives (adjust if yours differ). */
      if (C(0)=='F' && C(1)=='L') {
          moveCarLeft((double)90);
          finishCheck();
          ack("FL00");
          return;
      }
      if (C(0)=='F' && C(1)=='R') {
          moveCarRight((double)90);
          finishCheck();
          ack("FR00");
          return;
      }
      /* Backward-left/right: treat as negative turns if your API uses sign,
         or just reuse the same 90° turn primitives if turning-in-place. */
      if (C(0)=='B' && C(1)=='L') {
          moveCarLeft((double)(-90));   /* if your API expects sign for back-left */
          finishCheck();
          ack("BL00");
          return;
      }
      if (C(0)=='B' && C(1)=='R') {
          moveCarRight((double)(-90));  /* if your API expects sign for back-right */
          finishCheck();
          ack("BR00");
          return;
      }
  }

  /* --- SNAP --- (tell the Pi to capture now) */
  if (n == 4 && C(0)=='S' && C(1)=='N' && C(2)=='A' && C(3)=='P') {
      /* Notify RPi; you can also pulse a GPIO if you prefer a hard signal */
      ack("SNAP");
      return;
  }

  /* --- FIN --- (end-of-run) */
  if (n == 3 && C(0)=='F' && C(1)=='I' && C(2)=='N') {
      moveCarStop();
      e_brake = 1;
      leftTarget  = leftEncoderVal;
      rightTarget = rightEncoderVal;
      ack("FIN");
      return;
  }

  /* --- Legacy support (optional): keep old single-letter commands working --- */
  if (n >= 1) {
      uint8_t key = cmd[0];
      switch (key)
      {
        case 'D': case 'd':
          moveCarStop(); ack("STOP"); return;

        case 'G': case 'g':   /* gyro reset */
          while(!gyro_ready) osDelay(100);
          yaw_angle_deg = 0.0;
          servo_write(SERVO_CENTER);
          moveCarStop();
          leftTarget  = leftEncoderVal;
          rightTarget = rightEncoderVal;
          HAL_UART_Transmit(&huart3, (uint8_t*)"Gyro Reset Successfully\n", 25, 100);
          return;

        case 'X': case 'x':   /* system reset */
          ack("RESET");
          HAL_Delay(100);
          NVIC_SystemReset();
          return;

        default:
          break;
      }
  }

  /* If we drop through, it wasn't recognized */
  ack("ERR");   /* unknown command */
}
inline void ack(const char* s) {
  if (!s) return;
  HAL_UART_Transmit(&huart3, (uint8_t*)s, (uint16_t)strlen(s), 50);
  HAL_UART_Transmit(&huart3, (uint8_t*)"\n", 1, 50);
}
/* USER CODE END 4 */

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN 5 */
	  uint32_t t0 = HAL_GetTick();
	  while(!gyro_ready){ osDelay(1);}
	  moveCarRight(90);


  /* Infinite loop */
  for(;;)
  {
osDelay(1);
  }
  /* USER CODE END 5 */
}

/* USER CODE BEGIN Header_motors */
/**
* @brief Function implementing the MotorTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_motors */
void motors(void *argument)
{


    /* ===== helpers ===== */
    auto inline int clampi(int v, int lo, int hi){ return v<lo?lo:(v>hi?hi:v); }
    auto inline int absi(int v){ return v<0?-v:v; }

    auto inline int have_distance_goal(void){
        // small tolerance so we don’t flap for ±1–2 tick noise
        const int tol = 2;
        return (absi((int)(leftTarget  - leftEncoderVal))  > tol) ||
               (absi((int)(rightTarget - rightEncoderVal)) > tol);
    }

    // heading trim gain (deg -> PWM%), capped so it never overpowers wheel PIDs
    const float Kp_heading = 4.0f;   // start 1.0..2.0; tune on your floor
    const int   HD_CAP     = 30;     // max ± trim (%)

    // Servo proportional steering around center
    const float SERVO_DB_DEG   = 1.0f;    // deadband ±1°
    const float SERVO_SPAN_DEG = 15.0f;   // map ±15° -> ~35% of throw
    const float SERVO_GAIN     = 0.35f / SERVO_SPAN_DEG;

    // task init
    servo_write(SERVO_CENTER);
    MotorA_SetSpeed(0);
    MotorB_SetSpeed(0);
    times_acceptable = 0;

    for (;;)
    {
        /* 0) Emergency stop */
        if (e_brake) {
            MotorA_SetSpeed(0);
            MotorB_SetSpeed(0);
            servo_write(SERVO_CENTER);
            osDelay(2);
            times_acceptable = 0;
            continue;
        }

        /* 1) compute current errors */
        int   errL_ticks = (int)(leftTarget  - leftEncoderVal);
        int   errR_ticks = (int)(rightTarget - rightEncoderVal);
        float err_heading = target_angle_deg - yaw_angle_deg;

        /* 2) mode selection */
        if (!turning) {
            /* ===== DISTANCE MODE: wheel position PID + continuous heading trim =====
               Uses your PID_Control_pos(). We blend a small heading trim so the
               robot holds the frozen heading while moving. */
            int outL = PID_Control_pos(errL_ticks);  // your function, returns -100..100
            int outR = PID_Control_pos(errR_ticks);  // your function

            // continuous heading trim (left gets -hd, right gets +hd)
            int hd = (int)(Kp_heading * err_heading);
            hd = clampi(hd, -HD_CAP, HD_CAP);

            int pwmL = clampi(outL - hd, -100, 100);
            int pwmR = clampi(outR + hd, -100, 100);

            MotorA_SetSpeed(pwmL);
            MotorB_SetSpeed(pwmR);

            // Servo: proportional bias with small deadband to keep wheels straight
            if (fabsf(err_heading) <= SERVO_DB_DEG) {
                servo_write(SERVO_CENTER);
            } else {
                int span  = (SERVO_RIGHT - SERVO_CENTER);
                int delta = (int)(span * (SERVO_GAIN * err_heading));
                int duty  = SERVO_CENTER + delta;
                if (duty < SERVO_LEFT)  duty = SERVO_LEFT;
                if (duty > SERVO_RIGHT) duty = SERVO_RIGHT;
                servo_write(duty);
            }

            // Let your PID functions manage times_acceptable (they already increment
            // near target). We just avoid artificially incrementing here.
        }
        else if (turning) {
            /* ===== ANGLE-HOLD MODE: only if we are explicitly turning ===== */
            int turn = PID_Control_angle(err_heading);
            const int TURN_MIN = PWM_MIN_EFF;  // or try 44 to start
            if (turn != 0) {
                int s = (turn > 0) ? +1 : -1;
                if (abs(turn) < TURN_MIN) turn = s * TURN_MIN;
            }

            int pwmL = clampi(+turn, -75, 75);
            int pwmR = clampi(-turn, -75, 75);

            /* (D) preserve delta through deadband here too */
            int minmag = absi(pwmL) < absi(pwmR) ? absi(pwmL) : absi(pwmR);
            if (minmag > 0 && minmag < PWM_MIN_EFF) {
                int lift = PWM_MIN_EFF - minmag;
                if (absi(pwmL) == minmag) pwmL += (pwmL >= 0 ? +1 : -1) * lift;
                if (absi(pwmR) == minmag) pwmR += (pwmR >= 0 ? +1 : -1) * lift;
            }

            MotorA_SetSpeed(pwmR);
            MotorB_SetSpeed(pwmL);

            if (fabsf(err_heading) <= SERVO_DB_DEG) {
                servo_write(SERVO_CENTER);
            } else {
                if (err_heading > 0) {
                    servo_write((SERVO_CENTER * 3 + SERVO_LEFT) / 4);
                } else {
                    servo_write((SERVO_CENTER * 3 + SERVO_RIGHT) / 4);
                }
            }
        }

        osDelay(2);  // ~500 Hz loop (adjust as needed)
    }
}


/* USER CODE BEGIN Header_encoder_task */
/**
* @brief Function implementing the EncoderTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_encoder_task */
void encoder_task(void *argument)
{
  /* USER CODE BEGIN encoder_task */
  /* Infinite loop */


		    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);  // Left (swap if needed)
		    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);  // Right


		    _raw2_prev = __HAL_TIM_GET_COUNTER(&htim2);
		    _raw3_prev = __HAL_TIM_GET_COUNTER(&htim3);

		    uint32_t lastAccum = HAL_GetTick();
	//	    uint32_t lastPrint = 0;

		    for (;;)
		    {

		        if (HAL_GetTick() - lastAccum >= 10) {
		            uint16_t r2 = __HAL_TIM_GET_COUNTER(&htim2);
		            uint16_t r3 = __HAL_TIM_GET_COUNTER(&htim3);


		            int16_t d2 = delta16(r2, _raw2_prev);
		            int16_t d3 = delta16(r3, _raw3_prev);

		            _raw2_prev = r2;
		            _raw3_prev = r3;


		            leftEncoderVal  += ENC_DIR_L * d2;   // TIM2 → Left
		            rightEncoderVal += ENC_DIR_R * d3;
		            lastAccum = HAL_GetTick();
		        }

		        /* debug print to OLED every 500 ms */
		        /*
		        if (HAL_GetTick() - lastPrint >= 500) {

		            OLED_Clear();
		            OLED_ShowString(0, 0,  "Encoders:");

		            char buf[32];
		            sprintf(buf, "L: %ld", (long)leftEncoderVal);
		            OLED_ShowString(0, 16, buf);
		            sprintf(buf, "R: %ld", (long)rightEncoderVal);
		            OLED_ShowString(0, 32, buf);


		            sprintf(buf, "T2: %5u", (unsigned)__HAL_TIM_GET_COUNTER(&htim2));
		            OLED_ShowString(0, 48, buf);

		            OLED_Refresh_Gram();

		           lastPrint = HAL_GetTick();

		        } */

		        osDelay(1);
		    }
  /* USER CODE END encoder_task */
}

/* USER CODE BEGIN Header_gyro_task */
/**
* @brief Function implementing the GyroscopeTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_gyro_task */
void gyro_task(void *argument)
{
  /* USER CODE BEGIN gyro_task */
  /* Infinite loop */

	    OLED_ShowString(0,0,"ICM20948 init");
	    OLED_Refresh_Gram();

	    /* Probe should already have set ICM_addr; if not, call icm_probe() first */
	    if (!ICM_addr) {
	        if (!icm_probe()) {
	            OLED_ShowString(0,16,"Probe FAIL");
	            OLED_Refresh_Gram();
	            for(;;) osDelay(1000);
	        }
	    }

	    icm_wake_enable_gyro();
	    OLED_ShowString(0,16,"Wake OK");
	    OLED_Refresh_Gram();

	    /* ---- Bias calibration (keep robot absolutely still!) ---- */
	    int32_t sum = 0;
	    const int N = 400;                // ~2 s at 5 ms/sample
	    int16_t gx, gy, gz;
	    for (int i=0; i<N; ++i) {
	        if (icm_read_gyro_xyz(&gx,&gy,&gz) == HAL_OK) {
	            sum += gz;
	        }
	        osDelay(5);
	    }
	    _gyro_bias_lsb = (float)sum / (float)N;
	    yaw_rate_dps = 0.0f;
	    yaw_angle_deg = 0.0f;
	    _gyro_last_ms = HAL_GetTick();
	    gyro_ready = 1;

	    OLED_ShowString(0,32,"Bias OK");
	    OLED_Refresh_Gram();

	    /* ---- Stream yaw (Z) ---- */
	    uint32_t lastPrint = 0;
	    for (;;)
	    {
	        if (icm_read_gyro_xyz(&gx,&gy,&gz) == HAL_OK)
	        {
	            /* remove bias, convert to dps, low-pass */
	            float z_lsb = (float)gz - _gyro_bias_lsb;
	            float z_dps = z_lsb / GYRO_SENS_LSB_PER_DPS;

	            /* LPF */
	            yaw_rate_dps = yaw_rate_dps*(1.0f - GYRO_LP_ALPHA) + z_dps*GYRO_LP_ALPHA;

	            /* integrate heading */
	            uint32_t now = HAL_GetTick();
	            float dt = (now - _gyro_last_ms) / 1000.0f;
	            _gyro_last_ms = now;
	            yaw_angle_deg += yaw_rate_dps * dt;

	            /* debug print every 200 ms */
	            if (now - lastPrint >= 200) {
	                char line[24];
	                OLED_Clear();
	                OLED_ShowString(0,0,"Gyro Z (dps):");
	                snprintf(line, sizeof(line), "%7.2f", yaw_rate_dps);
	                OLED_ShowString(0,16,line);
	                OLED_ShowString(0,32,"Yaw (deg):");
	                snprintf(line, sizeof(line), "%7.2f", yaw_angle_deg);
	                OLED_ShowString(0,48,line);
	                OLED_Refresh_Gram();
	                lastPrint = now;

	            }
	        }
	        OLED_Refresh_Gram();

	        osDelay(10);
	    }


  /* USER CODE END gyro_task */
}

/* USER CODE BEGIN Header_rpi_task */
/**
* @brief Function implementing the RPITask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_rpi_task */
void rpi_task(void *argument)
{
  /* USER CODE BEGIN rpi_task */
  /* Infinite loop */

	  typedef enum {
	    STATE_WAIT_FOR_START = 0,
	    STATE_RECEIVING,
	    STATE_PROCESS_COMMAND
	  } RpiCmdState_t;

	  RpiCmdState_t state = STATE_WAIT_FOR_START;

	  uint8_t  cmdBuf[COMMAND_MAX_SIZE];
	  uint16_t cmdLen = 0;
	  uint32_t lastByteTick = 0;

	  for (;;)
	  {
	    /* drain bytes from UART ring buffer */
	    while (readIndex != writeIndex)
	    {
	      uint8_t b = rxBuffer[readIndex];
	      readIndex = (uint16_t)((readIndex + 1U) % RX_BUFFER_SIZE);
	      lastByteTick = HAL_GetTick();

	      switch (state)
	      {
	        case STATE_WAIT_FOR_START:
	          if (b == COMMAND_START_BYTE) { cmdLen = 0; state = STATE_RECEIVING; }
	          break;

	        case STATE_RECEIVING:
	          if (b == COMMAND_END_BYTE) {
	            if (cmdLen < COMMAND_MAX_SIZE) {
	              cmdBuf[cmdLen++] = b;        /* keep '>' for ValidateCommand() */
	              state = STATE_PROCESS_COMMAND;
	            } else {
	              state = STATE_WAIT_FOR_START; cmdLen = 0;
	            }
	          } else {
	            if (cmdLen < COMMAND_MAX_SIZE) {
	              cmdBuf[cmdLen++] = b;
	            } else {
	              state = STATE_WAIT_FOR_START; cmdLen = 0;
	            }
	          }
	          break;

	        default: break;
	      }

	      if (state == STATE_PROCESS_COMMAND) break; /* execute immediately */
	    }

	    /* timeout partial frames */
	    if (state == STATE_RECEIVING) {
	      if ((HAL_GetTick() - lastByteTick) > COMMAND_TIMEOUT_MS) {
	        state = STATE_WAIT_FOR_START;
	        cmdLen = 0;
	      }
	    }

	    /* validate & execute */
	    if (state == STATE_PROCESS_COMMAND) {
	      if (cmdLen >= 1 && ValidateCommand(cmdBuf, cmdLen)) {
	        ProcessCommand(cmdBuf, cmdLen);
	      }
	      state = STATE_WAIT_FOR_START;
	      cmdLen = 0;
	    }

	    osDelay(1);
	  }


  /* USER CODE END rpi_task */
}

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
