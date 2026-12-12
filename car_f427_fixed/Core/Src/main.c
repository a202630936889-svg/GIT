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
#include "Motor.h"
#include "Chassis.h"
#include "Servo.h"
#include "ps2.h"
#include "DebugUart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* ---- 主循环节拍 ---- */
#define CTRL_PERIOD_MS        10U     /* 10ms 一个控制周期 = 100Hz */
#define LED_HEARTBEAT_MS      500U    /* LED_RUN 亮灭各 500ms */
#define DEBUG_PRINT_MS        200U    /* 串口调试遥测 200ms 打印一次 (5Hz) */

/* ---- 手柄 ---- */
#define PS2_LOST_FRAMES       30U     /* 连续 30 帧读失败（约 300ms）判定掉线 */
#define AXIS_DEADZONE         18      /* 中位盲区，原始值 0..127 之间 */
/* 0x80 两侧的行程其实不对称：向左/上有 128 格，向右/下只有 127 格。
 * 分母取较短的一侧，正反方向推到最边上才都是满量程 ±1000。 */
#define AXIS_SPAN             ((int32_t)PS2_AXIS_CENTER - (int32_t)AXIS_DEADZONE - 1)

/* ---- 舵机 ---- */
#define SERVO_STEP            1       /* 每 10ms 走 1° -> 100°/s */
#define SERVO_L1_SIGN         (+1)    /* L1 让角度增大的方向，反了就改 -1 */
#define SERVO_BOOT_ANGLE      90      /* 上电初始角度 */

/* ---- LED 极性 ----
 * 主控板硬件手册：LED_RUN (PG6)、LED_ERR (PG7) 为低电平点亮。 */
#define LED_ACTIVE_LOW        1

/* ---- 排线诊断开关 ----
 * 1 = 不管手柄，上电就拉高 MOTOR_EN，四路 PWM 全 0（轮子刹住不转）。
 *     用来单独验证 PD3 -> J_CTRL Pin5 -> 驱动板 LED_EN 这条线是否通。
 * 0 = 正常遥控。 */
#ifndef DIAG_FORCE_EN
#define DIAG_FORCE_EN         0
#endif

/* ---- 舵机诊断开关 ----
 * 1 = 不管手柄，舵机自己在 0° <-> 180° 之间来回扫（单程 2 秒），
 *     LED_ERR 在 0° 一侧亮、180° 一侧灭，方便对照。电机不解锁。
 * 0 = 正常遥控。 */
#ifndef DIAG_SERVO_SWEEP
#define DIAG_SERVO_SWEEP      0
#endif
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static PS2_Data_t s_ps2;          /* 最近一帧手柄数据 */
static uint8_t    s_ps2_fresh;    /* 本拍收到有效帧 */
static uint8_t    s_ps2_ok;       /* 通信正常（1 = 在线） */
static uint16_t   s_lost;         /* 连续失败帧数 */
static uint8_t    s_armed;        /* 已解锁，允许输出功率 */
static uint8_t    s_servo_angle;  /* 当前舵机角度 0..180 */
static int16_t    s_cmd_vx;       /* 当前下发给底盘的三轴目标（千分制） */
static int16_t    s_cmd_vy;
static int16_t    s_cmd_wz;
static uint8_t    s_beat_led;     /* 心跳灯当前状态 */
static uint32_t   s_tick;         /* 上一拍 HAL_GetTick() */
static uint32_t   s_beat;         /* 心跳计时基准 */
static uint32_t   s_dbg_tick;     /* 串口定时打印基准 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ==========================================================================
 *  应用层：PS2 手柄 -> 麦轮底盘 + 舵机
 *
 *  键位：
 *    左摇杆 上下   前进 / 后退      （推得越远越快，速度与行程成比例）
 *    左摇杆 左右   右横移 / 左横移
 *    右摇杆 左右   左转 / 右转
 *    L1 / L2       舵机 正转 / 反转（按住移动，松手停）
 *    SELECT        急停（按住期间不解锁，松手后摇杆回中自动重新解锁）
 *
 *  解锁策略（刻意做成无感，不用额外按键）：
 *    手柄在线 + 三轴回中 -> 自动解锁，拉高 MOTOR_EN
 *    单帧失败            -> 速度目标清零，舵机保持最后的 PWM
 *    持续掉线 / SELECT   -> 关闭 MOTOR_EN 并清零 PWM
 *  ========================================================================== */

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

/* 摇杆原始值换算成千分制速度。
 *   raw  : 0x00 在左/上，0x80 居中，0xFF 在右/下
 *   sign : -1 表示"上/左为正"，+1 表示"下/右为正"
 * 中位去掉 AXIS_DEADZONE 的盲区后重新映射到 -1000..+1000，
 * 所以推到最边上就是满量程，中间是线性的。 */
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

/* 读一帧手柄，维护在线状态，并确保接收器工作在模拟模式 */
static void App_ServicePs2(void)
{
    static uint16_t s_digital = 0U;   /* 连续停留在数字模式的帧数 */
    PS2_Data_t d;

    s_ps2_fresh = PS2_Read(&d);
    if (s_ps2_fresh == 0U)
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
        /* 停在数字模式：摇杆只有 0x00/0x80/0xFF 三档，速度就不成比例了。
         * 克隆接收器不会自己进模拟模式，每 500ms 重发一次配置序列。 */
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

/* 同向按键连续两帧才移动，松手或丢帧立即停止更新角度。 */
static void App_ServiceServo(void)
{
    static int16_t previous_step;
    int16_t angle;
    int16_t step = 0;

    if (s_ps2_fresh == 0U)
    {
        previous_step = 0;
        return;
    }

    if ((s_ps2.buttons & PS2_BTN_L1) != 0U)
    {
        step += (int16_t)(SERVO_STEP * SERVO_L1_SIGN);
    }
    if ((s_ps2.buttons & PS2_BTN_L2) != 0U)
    {
        step -= (int16_t)(SERVO_STEP * SERVO_L1_SIGN);
    }

    if ((step == 0) || (step != previous_step))
    {
        previous_step = step;
        return;
    }

    angle = (int16_t)s_servo_angle + step;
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

/* 底盘 + 解锁状态机 */
static void App_ControlChassis(void)
{
    int16_t vx;
    int16_t vy;
    int16_t wz;

#if DIAG_FORCE_EN
    /* 诊断：四路 PWM 全 0（双下管刹车，轮子不会转），只把 MOTOR_EN 拉高 */
    Chassis_Mix(0, 0, 0);
    s_armed = 1U;
    if (Motor_IsEnabled() == 0U)
    {
        Motor_Enable();
    }
    return;
#endif

    if ((s_ps2_ok == 0U) ||
        ((s_ps2_fresh != 0U) &&
         (((s_ps2.buttons & PS2_BTN_SELECT) != 0U) || (PS2_IsAnalog() == 0U))))
    {
        if ((s_armed != 0U) || (Motor_IsEnabled() != 0U))
        {
            Chassis_Stop();
        }
        s_cmd_vx = 0;
        s_cmd_vy = 0;
        s_cmd_wz = 0;
        s_armed = 0U;
        return;
    }

    if (s_ps2_fresh == 0U)
    {
        s_cmd_vx = 0;
        s_cmd_vy = 0;
        s_cmd_wz = 0;
        Chassis_Mix(0, 0, 0);
        return;
    }

    vx = App_Axis(s_ps2.left_y,  -1);   /* 上推 = 前进 */
    vy = App_Axis(s_ps2.left_x,  +1);   /* 右推 = 右移 */
    wz = App_Axis(s_ps2.right_x, -1);   /* 左推 = 逆时针 */

    /* 新的模拟帧且三轴回中才可从上锁状态重新解锁。 */
    if (s_armed == 0U)
    {
        if ((vx != 0) || (vy != 0) || (wz != 0))
        {
            s_cmd_vx = 0;
            s_cmd_vy = 0;
            s_cmd_wz = 0;
            return;
        }
        s_armed = 1U;
        Motor_Enable();
    }

    s_cmd_vx = vx;
    s_cmd_vy = vy;
    s_cmd_wz = wz;
    Chassis_Mix(vx, vy, wz);
}

/* 指示灯 */
static void App_ServiceLeds(void)
{
    uint32_t now;

    now = HAL_GetTick();

    /* LED_RUN 心跳：只要在闪就说明主循环没卡死 */
    if ((now - s_beat) >= LED_HEARTBEAT_MS)
    {
        s_beat     = now;
        s_beat_led = (uint8_t)(s_beat_led ^ 1U);
        App_LedRun(s_beat_led);
    }

    /* LED_ERR 故障码（看一眼就知道卡在哪一步）：
     *   常亮              接收器在 DAT 上完全没应答（DAT 恒为高）
     *   快闪 10Hz         DAT 上有数据，但不是合法 PS2 帧（线序/时序）
     *   慢闪 2Hz          通信正常，但接收器停在数字模式
     *   每秒短闪一下      模拟模式正常，摇杆没回中 或 SELECT 按着
     *   灭                已解锁，MOTOR_EN 已拉高 */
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
}

static const char *App_Ps2LinkStr(void)
{
    uint8_t link = PS2_GetLink();

    if (s_ps2_ok != 0U)
    {
        return "OK";
    }
    if (link == PS2_LINK_GARBAGE)
    {
        return "BAD";
    }
    return "NONE";
}

static void App_PrintDebugLine(void)
{
    DebugUart_Printf(
        "[DBG] ps2=%s(%s) arm=%u stk=(%u,%u,%u) cmd=(%d,%d,%d) whl=(%d,%d,%d,%d) sv=%u\r\n",
        App_Ps2LinkStr(),
        (PS2_IsAnalog() != 0U) ? "ANA" : "DIG",
        (unsigned int)s_armed,
        (unsigned int)s_ps2.left_x,
        (unsigned int)s_ps2.left_y,
        (unsigned int)s_ps2.right_x,
        (int)s_cmd_vx,
        (int)s_cmd_vy,
        (int)s_cmd_wz,
        (int)Chassis_GetOutput(0U),
        (int)Chassis_GetOutput(1U),
        (int)Chassis_GetOutput(2U),
        (int)Chassis_GetOutput(3U),
        (unsigned int)s_servo_angle);
}

static void App_ServiceUart(void)
{
    uint32_t now = HAL_GetTick();
    DebugUart_Cmd_t cmd = DebugUart_PollCmd();

    if (cmd == DEBUG_CMD_TOGGLE_LED)
    {
        s_beat_led = (uint8_t)(s_beat_led ^ 1U);
        s_beat     = now;
        App_LedRun(s_beat_led);
        DebugUart_Printf("Pin Toggle Already (LED_RUN=%u)\r\n", (unsigned int)s_beat_led);
    }
    else if (cmd == DEBUG_CMD_STATUS)
    {
        App_PrintDebugLine();
    }

    if ((DebugUart_IsStreamOn() != 0U) && ((now - s_dbg_tick) >= DEBUG_PRINT_MS))
    {
        s_dbg_tick = now;
        App_PrintDebugLine();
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
  MX_TIM1_Init();
  MX_TIM8_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */
  App_LedRun(0U);
  App_LedErr(1U);          /* 还没握手，先亮故障灯 */

  Chassis_Init();          /* 内部调用 Motor_Init，结束后 MOTOR_EN 保持低电平 */
  Servo_Init();

  s_servo_angle = (uint8_t)SERVO_BOOT_ANGLE;
  Servo_SetAngle((int16_t)s_servo_angle);

  PS2_Init();              /* 开 DWT、总线进空闲电平、等接收器上电稳定 */
  PS2_SetupAnalogMode();   /* 开机先主动切一次模拟模式，不等它自己报数字模式 */

  DebugUart_Init();        /* J_UART1 (PA9/PA10) 115200 8N1 调试串口 */
  DebugUart_Printf("\r\n=== car_f427 boot: 180MHz USART1=115200 ===\r\n");
  DebugUart_Printf("cmds: h=help s=status p=stream t/c1234=toggle_led\r\n");

#if CHASSIS_SELFTEST
  DebugUart_Printf("[DBG] selftest start\r\n");
  Chassis_SelfTest();      /* ★ 只在架空车轮时打开 */
  DebugUart_Printf("[DBG] selftest done\r\n");
#endif

  s_tick = HAL_GetTick();
  s_beat = s_tick;
  s_dbg_tick = s_tick;

#if DIAG_SERVO_SWEEP
  {
    int16_t a   = 0;
    int16_t dir = 1;

    while (1)
    {
      Servo_SetAngle(a);
      App_LedErr((uint8_t)((a < 90) ? 1U : 0U));
      App_ServiceLeds();          /* 保留 RUN 心跳；LED_ERR 下一行再覆盖 */
      App_LedErr((uint8_t)((a < 90) ? 1U : 0U));

      a = (int16_t)(a + dir);
      if (a >= (int16_t)SERVO_ANGLE_MAX) { a = (int16_t)SERVO_ANGLE_MAX; dir = -1; }
      if (a <= 0)                        { a = 0;                        dir =  1; }

      HAL_Delay(11U);             /* 180 步 x 11ms ≈ 2s 单程 */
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
    /* 固定 10ms 节拍跑一遍：读手柄 -> 解算 -> 限斜率输出 -> 舵机 -> 指示灯。
     * PS2 一帧要 1.6ms 左右，10ms 周期下 CPU 占用约 16%，留足余量。 */
    if ((HAL_GetTick() - s_tick) >= CTRL_PERIOD_MS)
    {
      s_tick = HAL_GetTick();

      App_ServicePs2();
      App_ControlChassis();
      Chassis_Update();
      App_ServiceServo();
      App_ServiceLeds();
      App_ServiceUart();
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
