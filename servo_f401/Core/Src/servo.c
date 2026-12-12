#include "servo.h"
#include "tim.h"

static uint8_t s_angle = 90U;

void Servo_Init(void)
{
    Servo_SetAngle(90);

    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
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

    s_angle = (uint8_t)angle;

    pulse = SERVO_PULSE_MIN_US
          + ((uint32_t)s_angle * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US)) / SERVO_ANGLE_MAX;

    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse);
}

uint8_t Servo_GetAngle(void)
{
    return s_angle;
}
