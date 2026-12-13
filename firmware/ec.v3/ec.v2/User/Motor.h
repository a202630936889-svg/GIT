#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

/*
 * TIM1/TIM8 的计数器周期 ARR = 999，所以 CCR = 1000 才是 100% 占空比。
 *
 * ★ 铁律：占空比最高 95%（CCR ≤ 950）。
 *   Chassis_4WD_555 用的是 IR2104S 自举驱动，上管靠 1uF 自举电容供电。
 *   PWM 一旦给到 100%，下管永远没有导通时间，自举电容补不到电，
 *   几毫秒后上管就会自己关断 —— 表现为"电机突然没劲、发热、抖动"。
 */
#define MOTOR_PWM_MAX   950U

typedef enum
{
    MOTOR_1 = 0,   /* 左前轮 FL  TIM1_CH1/CH2  PE9 / PE11 */
    MOTOR_2,       /* 右前轮 FR  TIM1_CH3/CH4  PE13/PE14 */
    MOTOR_3,       /* 左后轮 RL  TIM8_CH1/CH2  PC6 / PC7  */
    MOTOR_4        /* 右后轮 RR  TIM8_CH3/CH4  PC8 / PC9  */

} Motor_Channel_t;

void Motor_Init(void);

/* 总使能 MOTOR_EN (PD3)：拉高才允许功率级输出，拉低=四轮高阻/自由滑行 */
void Motor_Enable(void);
void Motor_Disable(void);

/* 按当前占空比正转/反转。"正转"= 车轮向前滚（内部已做左右侧极性修正） */
void Motor_Forward(Motor_Channel_t motor);
void Motor_Reverse(Motor_Channel_t motor);

/* 双下管导通刹车（MOTOR_EN 必须为高才有效） */
void Motor_Brake(Motor_Channel_t motor);

/* 原始接口：pwm 范围 -MOTOR_PWM_MAX .. +MOTOR_PWM_MAX，0 = 刹车 */
void Motor_SetSigned(Motor_Channel_t motor, int16_t pwm);

/* 统一设定四轮占空比百分比 0..95（默认 20） */
void Motor_SetDuty(uint8_t percent);
uint8_t Motor_GetDuty(void);

#endif
