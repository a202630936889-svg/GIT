/* USER CODE BEGIN Header */

/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Motor.h"
#include "Chassis.h"
#include "Servo.h"
#include "ps2.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define CTRL_PERIOD_MS        10U
#define LED_HEARTBEAT_MS      500U

#define PS2_LOST_FRAMES       30U
#define AXIS_DEADZONE         18

#define AXIS_SPAN             ((int32_t)PS2_AXIS_CENTER - (int32_t)AXIS_DEADZONE - 1)

#define SERVO_STEP            1
#define SERVO_L1_SIGN         (+1)
#define SERVO_BOOT_ANGLE      90

#define LED_ACTIVE_LOW        1

#ifndef DIAG_FORCE_EN
#define DIAG_FORCE_EN         0
#endif

#ifndef DIAG_SERVO_SWEEP
#define DIAG_SERVO_SWEEP      0
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static PS2_Data_t s_ps2;
static uint8_t    s_ps2_ok;
static uint16_t   s_lost;
static uint8_t    s_armed;
static uint8_t    s_estop;
static uint8_t    s_centered;
static uint8_t    s_servo_angle;
static uint8_t    s_beat_led;
static uint32_t   s_tick;
static uint32_t   s_beat;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static void App_LedRun(uint8_t on)
{
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_RUN_GPIO_Port, LED_RUN_Pin,
                      (on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(LED_RUN_GPIO_Port, LED_RUN_Pin,
                      (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

static void App_LedErr(uint8_t on)
{
#if LED_ACTIVE_LOW
    HAL_GPIO_WritePin(LED_ERR_GPIO_Port, LED_ERR_Pin,
                      (on != 0U) ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(LED_ERR_GPIO_Port, LED_ERR_Pin,
                      (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
}

static int16_t App_Axis(uint8_t raw, int16_t sign)
{
    int32_t d = ((int32_t)raw - (int32_t)PS2_AXIS_CENTER) * (int32_t)sign;
    int32_t v;

    if (d > (int32_t)AXIS_DEADZONE)
    {
        d -= (int32_t)AXIS_DEADZONE;
    }
    else if (d < -(int32_t)AXIS_DEADZONE)
    {
        d += (int32_t)AXIS_DEADZONE;
    }
    else
    {
        d = 0;
    }

    v = (d * (int32_t)CHASSIS_FULL) / AXIS_SPAN;

    if (v >  (int32_t)CHASSIS_FULL) { v =  (int32_t)CHASSIS_FULL; }
    if (v < -(int32_t)CHASSIS_FULL) { v = -(int32_t)CHASSIS_FULL; }

    return (int16_t)v;
}

static void App_ServicePs2(void)
{
    static uint16_t s_digital = 0U;
    PS2_Data_t d;

    if (PS2_Read(&d) == 0U)
    {
        if (s_lost < 0xFFFFU)
        {
            s_lost++;
        }
        if (s_lost >= PS2_LOST_FRAMES)
        {
            s_ps2_ok = 0U;
        }
        return;
    }

    s_ps2  = d;
    s_lost = 0U;
    s_ps2_ok = 1U;

    if (PS2_IsAnalog() == 0U)
    {

        s_digital++;
        if (s_digital >= 50U)
        {
            s_digital = 0U;
            PS2_SetupAnalogMode();
        }
    }
    else
    {
        s_digital = 0U;
    }
}

static void App_ServiceServo(void)
{
    int16_t angle;
    uint8_t changed;

    if (s_ps2_ok == 0U)
    {
        return;
    }

    angle   = (int16_t)s_servo_angle;
    changed = 0U;

    if ((s_ps2.buttons & PS2_BTN_L1) != 0U)
    {
        angle  += (int16_t)(SERVO_STEP * SERVO_L1_SIGN);
        changed = 1U;
    }
    if ((s_ps2.buttons & PS2_BTN_L2) != 0U)
    {
        angle  -= (int16_t)(SERVO_STEP * SERVO_L1_SIGN);
        changed = 1U;
    }

    if (changed == 0U)
    {
        return;
    }

    if (angle < 0)
    {
        angle = 0;
    }
    if (angle > (int16_t)SERVO_ANGLE_MAX)
    {
        angle = (int16_t)SERVO_ANGLE_MAX;
    }

    if ((uint8_t)angle != s_servo_angle)
    {
        s_servo_angle = (uint8_t)angle;
        Servo_SetAngle(angle);
    }
}

static void App_ControlChassis(void)
{
    int16_t vx;
    int16_t vy;
    int16_t wz;
    uint8_t centered;

    vx       = 0;
    vy       = 0;
    wz       = 0;
    centered = 0U;

#if DIAG_FORCE_EN

    Chassis_Mix(0, 0, 0);
    s_armed = 1U;
    if (Motor_IsEnabled() == 0U)
    {
        Motor_Enable();
    }
    return;
#endif

    if (s_ps2_ok != 0U)
    {
        vx = App_Axis(s_ps2.left_y,  -1);
        vy = App_Axis(s_ps2.left_x,  +1);
        wz = App_Axis(s_ps2.right_x, -1);

        if ((vx == 0) && (vy == 0) && (wz == 0))
        {
            centered = 1U;
        }
    }
    s_centered = centered;

    if ((s_ps2_ok != 0U) && ((s_ps2.buttons & PS2_BTN_SELECT) != 0U))
    {
        s_estop = 1U;
        s_armed = 0U;
    }
    else
    {
        s_estop = 0U;
    }

    if ((s_armed == 0U) && (s_estop == 0U) &&
        (s_ps2_ok != 0U) && (PS2_IsAnalog() != 0U) && (centered != 0U))
    {
        s_armed = 1U;
        Motor_Enable();
    }

    if (s_ps2_ok == 0U)
    {
        s_armed = 0U;
    }

    if (s_armed == 0U)
    {
        vx = 0;
        vy = 0;
        wz = 0;
    }

    Chassis_Mix(vx, vy, wz);

    if ((s_armed == 0U) &&
        (Chassis_GetOutputMaxAbs() == 0))
    {
        if (Motor_IsEnabled() != 0U)
        {
            Motor_Disable();
        }
    }
}

static void App_ServiceLeds(void)
{
    uint32_t now;

    now = HAL_GetTick();

    if ((now - s_beat) >= LED_HEARTBEAT_MS)
    {
        s_beat     = now;
        s_beat_led = (uint8_t)(s_beat_led ^ 1U);
        App_LedRun(s_beat_led);
    }

    if (s_armed != 0U)
    {
        App_LedErr(0U);
    }
    else if (s_ps2_ok == 0U)
    {
        if (PS2_GetLink() == PS2_LINK_GARBAGE)
        {
            App_LedErr((uint8_t)((((now / 50U) & 1U) != 0U) ? 1U : 0U));
        }
        else
        {
            App_LedErr(1U);
        }
    }
    else if (PS2_IsAnalog() == 0U)
    {
        App_LedErr((uint8_t)((((now / 250U) & 1U) != 0U) ? 1U : 0U));
    }
    else
    {
        App_LedErr((uint8_t)(((now % 1000U) < 100U) ? 1U : 0U));
    }
    (void)s_centered;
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
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */
  App_LedRun(0U);
  App_LedErr(1U);

  Chassis_Init();
  Servo_Init();

  s_servo_angle = (uint8_t)SERVO_BOOT_ANGLE;
  Servo_SetAngle((int16_t)s_servo_angle);

  PS2_Init();
  PS2_SetupAnalogMode();

#if CHASSIS_SELFTEST
  Chassis_SelfTest();
#endif

  s_tick = HAL_GetTick();
  s_beat = s_tick;

#if DIAG_SERVO_SWEEP
  {
    int16_t a   = 0;
    int16_t dir = 1;

    while (1)
    {
      Servo_SetAngle(a);
      App_LedErr((uint8_t)((a < 90) ? 1U : 0U));
      App_ServiceLeds();
      App_LedErr((uint8_t)((a < 90) ? 1U : 0U));

      a = (int16_t)(a + dir);
      if (a >= (int16_t)SERVO_ANGLE_MAX) { a = (int16_t)SERVO_ANGLE_MAX; dir = -1; }
      if (a <= 0)                        { a = 0;                        dir =  1; }

      HAL_Delay(11U);
    }
  }
#endif
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    if ((HAL_GetTick() - s_tick) >= CTRL_PERIOD_MS)
    {
      s_tick = HAL_GetTick();

      App_ServicePs2();
      App_ControlChassis();
      Chassis_Update();
      App_ServiceServo();
      App_ServiceLeds();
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
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 12;
  RCC_OscInitStruct.PLL.PLLN = 360;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 7;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Activate the Over-Drive mode
  */
  if (HAL_PWREx_EnableOverDrive() != HAL_OK)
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
