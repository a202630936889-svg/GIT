#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

/* TIM1/TIM8 计数周期 ARR = 999，CCR = 1000 才是 100% 占空比。
 * 占空比硬限幅 95%：IR2104S 靠自举电容驱动上管，一旦 100% 就没有下管
 * 导通的时间给电容补电，上管会在几毫秒后自己关断。 */
#define MOTOR_ARR           999U
#define MOTOR_PWM_FULL      (MOTOR_ARR + 1U)
#define MOTOR_PWM_MAX       950U
#define MOTOR_NUM           4U

typedef enum
{
    MOTOR_1 = 0,   /* 左前 FL  TIM1_CH1/CH2  PE9 /PE11 */
    MOTOR_2,       /* 右前 FR  TIM1_CH3/CH4  PE13/PE14 */
    MOTOR_3,       /* 左后 RL  TIM8_CH1/CH2  PC6 /PC7  */
    MOTOR_4        /* 右后 RR  TIM8_CH3/CH4  PC8 /PC9  */
} Motor_Channel_t;

void    Motor_Init(void);

/* MOTOR_EN (PD3) 总使能：拉高功率级才输出，拉低四轮高阻可自由推动 */
void    Motor_Enable(void);
void    Motor_Disable(void);
uint8_t Motor_IsEnabled(void);

/* 原始接口：pwm 取 -950..+950，正值 = 车轮向前滚，0 = 刹车 */
void    Motor_SetSigned(Motor_Channel_t motor, int16_t pwm);

/* 双下管短接电枢的能耗刹车（要求 MOTOR_EN 为高） */
void    Motor_Brake(Motor_Channel_t motor);
void    Motor_BrakeAll(void);

/* 先清比较值再断 EN，避免下次使能瞬间残留占空比 */
void    Motor_CoastAll(void);

#endif
