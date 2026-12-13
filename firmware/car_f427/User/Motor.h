#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

#define MOTOR_ARR           999U
#define MOTOR_PWM_FULL      (MOTOR_ARR + 1U)
#define MOTOR_PWM_MAX       950U
#define MOTOR_NUM           4U

typedef enum
{
    MOTOR_1 = 0,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4
} Motor_Channel_t;

void    Motor_Init(void);

void    Motor_Enable(void);
void    Motor_Disable(void);
uint8_t Motor_IsEnabled(void);

void    Motor_SetSigned(Motor_Channel_t motor, int16_t pwm);

void    Motor_Brake(Motor_Channel_t motor);
void    Motor_BrakeAll(void);

void    Motor_CoastAll(void);

#endif
