#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

/* 舵机插在哪个口（数字就是 J_SV 的编号）：
 *   4 -> J_SV4  PF9  TIM14_CH1
 *   5 -> J_SV5  PH6  TIM12_CH1
 *   6 -> J_SV6  PH9  TIM12_CH2
 * 改这一个数字就能换口，不用碰别的文件。 */
#ifndef SERVO_JSV
#define SERVO_JSV            6
#endif

#if (SERVO_JSV < 4) || (SERVO_JSV > 6)
#error "SERVO_JSV 只支持 4 / 5 / 6"
#endif

/* SG90 的脉宽范围，对应 0° 和 180° */
#define SERVO_PULSE_MIN_US   500U
#define SERVO_PULSE_MAX_US   2500U
#define SERVO_ANGLE_MAX      180U

void    Servo_Init(void);
void    Servo_SetAngle(int16_t angle);
uint8_t Servo_GetAngle(void);

#endif
