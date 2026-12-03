#include "Motor.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;

#define PWM_MAX 950

#define MOTOR_EN_GPIO_Port GPIOD
#define MOTOR_EN_Pin GPIO_PIN_3

#define MOTOR_DUTY 20

static uint16_t motor_duty = 200;

/* 设置单路电机PWM */
static void Motor_SetCompare(
    Motor_Channel_t motor,
    uint16_t in1,
    uint16_t in2)
{
    switch (motor)
    {
        case MOTOR_1:

            __HAL_TIM_SET_COMPARE(
                &htim1,
                TIM_CHANNEL_1,
                in1);

            __HAL_TIM_SET_COMPARE(
                &htim1,
                TIM_CHANNEL_2,
                in2);

            break;

        case MOTOR_2:

            __HAL_TIM_SET_COMPARE(
                &htim1,
                TIM_CHANNEL_3,
                in1);

            __HAL_TIM_SET_COMPARE(
                &htim1,
                TIM_CHANNEL_4,
                in2);

            break;

        case MOTOR_3:

            __HAL_TIM_SET_COMPARE(
                &htim8,
                TIM_CHANNEL_1,
                in1);

            __HAL_TIM_SET_COMPARE(
                &htim8,
                TIM_CHANNEL_2,
                in2);

            break;

        case MOTOR_4:

            __HAL_TIM_SET_COMPARE(
                &htim8,
                TIM_CHANNEL_3,
                in1);

            __HAL_TIM_SET_COMPARE(
                &htim8,
                TIM_CHANNEL_4,
                in2);

            break;

        default:
            break;
    }
}

/* 初始化 */
void Motor_Init(void)
{
    Motor_Disable();

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

    Motor_Stop(MOTOR_1);
    Motor_Stop(MOTOR_2);
    Motor_Stop(MOTOR_3);
    Motor_Stop(MOTOR_4);

    motor_duty = 200;
}

/* 正转 */
void Motor_Forward(Motor_Channel_t motor)
{
    Motor_SetCompare(
        motor,
        motor_duty,
        0);
}

/* 反转 */
void Motor_Backward(Motor_Channel_t motor)
{
    Motor_SetCompare(
        motor,
        0,
        motor_duty);
}

/* 停止 */
void Motor_Stop(Motor_Channel_t motor)
{
    Motor_SetCompare(
        motor,
        0,
        0);
}

/* 设置占空比 */
void Motor_SetDuty(uint8_t duty)
{
    if (duty > 95)
        duty = 95;

    motor_duty =
        (uint16_t)(duty * 10);
}

/* 使能电机 */
void Motor_Enable(void)
{
    HAL_GPIO_WritePin(
        MOTOR_EN_GPIO_Port,
        MOTOR_EN_Pin,
        GPIO_PIN_SET);
}

/* 关闭电机驱动 */
void Motor_Disable(void)
{
    HAL_GPIO_WritePin(
        MOTOR_EN_GPIO_Port,
        MOTOR_EN_Pin,
        GPIO_PIN_RESET);
}