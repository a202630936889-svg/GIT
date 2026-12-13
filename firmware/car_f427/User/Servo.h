#ifndef __SERVO_H
#define __SERVO_H

#include "main.h"

#ifndef SERVO_JSV
#define SERVO_JSV            6
#endif

#if (SERVO_JSV < 4) || (SERVO_JSV > 6)
#error "SERVO_JSV 只支持 4 / 5 / 6"
#endif

#define SERVO_PULSE_MIN_US   500U
#define SERVO_PULSE_MAX_US   2500U
#define SERVO_ANGLE_MAX      180U

void    Servo_Init(void);
void    Servo_SetAngle(int16_t angle);
uint8_t Servo_GetAngle(void);

#endif
