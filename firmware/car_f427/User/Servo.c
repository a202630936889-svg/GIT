#include "Servo.h"

#define SERVO_TIM_PSC        89U
#define SERVO_TIM_ARR        19999U

#if (SERVO_JSV == 4)
  #define SERVO_TIM            TIM14
  #define SERVO_TIM_CLK_EN()   __HAL_RCC_TIM14_CLK_ENABLE()
  #define SERVO_GPIO_PORT      GPIOF
  #define SERVO_GPIO_PIN       GPIO_PIN_9
  #define SERVO_GPIO_CLK_EN()  __HAL_RCC_GPIOF_CLK_ENABLE()
  #define SERVO_GPIO_AF        GPIO_AF9_TIM14
  #define SERVO_CHANNEL        TIM_CHANNEL_1
#elif (SERVO_JSV == 5)
  #define SERVO_TIM            TIM12
  #define SERVO_TIM_CLK_EN()   __HAL_RCC_TIM12_CLK_ENABLE()
  #define SERVO_GPIO_PORT      GPIOH
  #define SERVO_GPIO_PIN       GPIO_PIN_6
  #define SERVO_GPIO_CLK_EN()  __HAL_RCC_GPIOH_CLK_ENABLE()
  #define SERVO_GPIO_AF        GPIO_AF9_TIM12
  #define SERVO_CHANNEL        TIM_CHANNEL_1
#elif (SERVO_JSV == 6)
  #define SERVO_TIM            TIM12
  #define SERVO_TIM_CLK_EN()   __HAL_RCC_TIM12_CLK_ENABLE()
  #define SERVO_GPIO_PORT      GPIOH
  #define SERVO_GPIO_PIN       GPIO_PIN_9
  #define SERVO_GPIO_CLK_EN()  __HAL_RCC_GPIOH_CLK_ENABLE()
  #define SERVO_GPIO_AF        GPIO_AF9_TIM12
  #define SERVO_CHANNEL        TIM_CHANNEL_2
#else
  #error "SERVO_JSV 只支持 4 / 5 / 6"
#endif

static TIM_HandleTypeDef s_htim;
static uint8_t s_angle = 90U;

void Servo_Init(void)
{
    GPIO_InitTypeDef   gpio = {0};
    TIM_OC_InitTypeDef oc   = {0};

    SERVO_GPIO_CLK_EN();
    SERVO_TIM_CLK_EN();

    gpio.Pin       = SERVO_GPIO_PIN;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = SERVO_GPIO_AF;
    HAL_GPIO_Init(SERVO_GPIO_PORT, &gpio);

    s_htim.Instance               = SERVO_TIM;
    s_htim.Init.Prescaler         = SERVO_TIM_PSC;
    s_htim.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_htim.Init.Period            = SERVO_TIM_ARR;
    s_htim.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_PWM_Init(&s_htim) != HAL_OK)
    {
        Error_Handler();
    }

    oc.OCMode     = TIM_OCMODE_PWM1;
    oc.Pulse      = 1500U;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(&s_htim, &oc, SERVO_CHANNEL) != HAL_OK)
    {
        Error_Handler();
    }

    HAL_TIM_PWM_Start(&s_htim, SERVO_CHANNEL);

    s_angle = 90U;
    Servo_SetAngle(90);
}

void Servo_SetAngle(int16_t angle)
{
    uint32_t pulse;

    if (angle < 0)
    {
        angle = 0;
    }
    else if (angle > (int16_t)SERVO_ANGLE_MAX)
    {
        angle = (int16_t)SERVO_ANGLE_MAX;
    }

    pulse = SERVO_PULSE_MIN_US +
            ((uint32_t)angle * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US)) / SERVO_ANGLE_MAX;

    __HAL_TIM_SET_COMPARE(&s_htim, SERVO_CHANNEL, pulse);

    s_angle = (uint8_t)angle;
}

uint8_t Servo_GetAngle(void)
{
    return s_angle;
}
