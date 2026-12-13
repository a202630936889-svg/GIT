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
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "ps2.h"
#include "servo.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define CTRL_PERIOD_MS     10U
#define ANGLE_STEP_HOLD    1
#define ANGLE_STEP_PRESS   10
#define PS2_LOST_MS        100U

#ifndef SERVO_SWEEP_ONLY
#define SERVO_SWEEP_ONLY   0
#endif
#define SELFTEST_STEP_MS   700U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

volatile uint8_t  g_ps2_connected = 0U;
volatile uint8_t  g_servo_angle   = 90U;
volatile uint8_t  g_debug_angle   = 255U;
PS2_Data_t        g_ps2;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
#if !SERVO_SWEEP_ONLY
static void Servo_RemoteControl(void);
#endif
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

#if !SERVO_SWEEP_ONLY

static void Servo_RemoteControl(void)
{
    static uint16_t last_buttons = 0U;
    static uint32_t last_ok_tick = 0U;

    uint16_t pressed;
    int16_t  angle;

    if (PS2_Read(&g_ps2) != 0U)
    {
        last_ok_tick    = HAL_GetTick();
        g_ps2_connected = 1U;
    }
    else if ((HAL_GetTick() - last_ok_tick) > PS2_LOST_MS)
    {
        g_ps2_connected = 0U;
        last_buttons    = 0U;
    }

    if (g_debug_angle <= SERVO_ANGLE_MAX)
    {
        Servo_SetAngle((int16_t)g_debug_angle);
        g_debug_angle = 255U;
    }

    if (g_ps2_connected == 0U)
    {
        g_servo_angle = Servo_GetAngle();
        return;
    }

    pressed      = (uint16_t)(g_ps2.buttons & (uint16_t)(~last_buttons));
    last_buttons = g_ps2.buttons;

    angle = (int16_t)Servo_GetAngle();

    if ((pressed & PS2_BTN_SQUARE) != 0U)
    {
        angle = 0;
    }
    else if ((pressed & PS2_BTN_TRIANGLE) != 0U)
    {
        angle = 90;
    }
    else if ((pressed & PS2_BTN_CIRCLE) != 0U)
    {
        angle = 180;
    }

    else if ((pressed & PS2_BTN_L1) != 0U)
    {
        angle -= ANGLE_STEP_PRESS;
    }
    else if ((pressed & PS2_BTN_R1) != 0U)
    {
        angle += ANGLE_STEP_PRESS;
    }

    else if ((g_ps2.buttons & PS2_BTN_LEFT) != 0U)
    {
        angle -= ANGLE_STEP_HOLD;
    }
    else if ((g_ps2.buttons & PS2_BTN_RIGHT) != 0U)
    {
        angle += ANGLE_STEP_HOLD;
    }

    Servo_SetAngle(angle);

    g_servo_angle = Servo_GetAngle();
}
#endif

static void Servo_SelfTest(void)
{
    static const uint8_t seq[] = { 0U, 180U, 90U };
    uint8_t i;

    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_RESET);
    for (i = 0U; i < (uint8_t)sizeof(seq); i++)
    {
        Servo_SetAngle((int16_t)seq[i]);
        g_servo_angle = seq[i];
        HAL_Delay(SELFTEST_STEP_MS);
    }
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, GPIO_PIN_SET);
}

#if SERVO_SWEEP_ONLY

static void Servo_Sweep(void)
{
    static int16_t angle = 90;
    static int8_t  dir   = 1;

    angle += dir;
    if (angle >= 180) { angle = 180; dir = -1; HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); }
    if (angle <= 0)   { angle = 0;   dir =  1; HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin); }
    Servo_SetAngle(angle);
    g_servo_angle = (uint8_t)angle;
}
#endif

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
  /* USER CODE BEGIN 2 */
  Servo_Init();
  HAL_Delay(300U);
  Servo_SelfTest();
  PS2_Init();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
#if SERVO_SWEEP_ONLY
    Servo_Sweep();
#else
    Servo_RemoteControl();

    if (g_ps2_connected != 0U)
    {
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,
                        (g_ps2.buttons != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    else
    {
      HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin,
                        (((HAL_GetTick() / 250U) & 1U) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
#endif

    HAL_Delay(CTRL_PERIOD_MS);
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
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE2);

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
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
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

  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
