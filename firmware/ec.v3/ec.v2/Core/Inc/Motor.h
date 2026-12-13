#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

typedef enum
{
    MOTOR_1 = 0,
    MOTOR_2,
    MOTOR_3,
    MOTOR_4

} Motor_Channel_t;

void Motor_Init(void);

void Motor_Forward(Motor_Channel_t motor);

void Motor_Backward(Motor_Channel_t motor);

void Motor_Stop(Motor_Channel_t motor);

void Motor_SetDuty(uint8_t duty);

void Motor_Enable(void);

void Motor_Disable(void);

#endif
