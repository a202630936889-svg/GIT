#include "Motor.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;

static const int8_t s_dir[MOTOR_NUM] =
{
    +1,
    -1,
    +1,
    -1
};

static uint8_t s_enabled = 0U;

static void Motor_WritePair(Motor_Channel_t motor, uint16_t in1, uint16_t in2)
{
    switch (motor)
    {
        case MOTOR_1:
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, in1);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, in2);
            break;

        case MOTOR_2:
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, in1);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, in2);
            break;

        case MOTOR_3:
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, in1);
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, in2);
            break;

        case MOTOR_4:
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, in1);
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, in2);
            break;

        default:
            break;
    }
}

void Motor_Init(void)
{
    uint8_t i;

    Motor_Disable();

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }

    Motor_Disable();
}

void Motor_Enable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
    s_enabled = 1U;
}

void Motor_Disable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
    s_enabled = 0U;
}

uint8_t Motor_IsEnabled(void)
{
    return s_enabled;
}

void Motor_SetSigned(Motor_Channel_t motor, int16_t pwm)
{
    int32_t value;

    if ((uint8_t)motor >= MOTOR_NUM)
    {
        return;
    }

    value = (int32_t)pwm * (int32_t)s_dir[motor];

    if (value > (int32_t)MOTOR_PWM_MAX)
    {
        value = (int32_t)MOTOR_PWM_MAX;
    }
    else if (value < -(int32_t)MOTOR_PWM_MAX)
    {
        value = -(int32_t)MOTOR_PWM_MAX;
    }

    if (value >= 0)
    {
        Motor_WritePair(motor, (uint16_t)value, 0U);
    }
    else
    {
        Motor_WritePair(motor, 0U, (uint16_t)(-value));
    }
}

void Motor_Brake(Motor_Channel_t motor)
{

    Motor_WritePair(motor, 0U, 0U);
}

void Motor_BrakeAll(void)
{
    uint8_t i;

    Motor_Enable();

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }
}

void Motor_CoastAll(void)
{
    uint8_t i;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }

    Motor_Disable();
}
