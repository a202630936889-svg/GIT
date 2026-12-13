#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"

#ifndef CHASSIS_SELFTEST
#define CHASSIS_SELFTEST    0
#endif

#define CHASSIS_FULL        1000

#define CHASSIS_SLEW_STEP   50

void    Chassis_Init(void);
void    Chassis_SelfTest(void);

void    Chassis_SetWheelRaw(uint8_t wheel, int16_t permille);

void    Chassis_Mix(int16_t vx, int16_t vy, int16_t wz);

void    Chassis_Update(void);

int16_t Chassis_GetOutputMaxAbs(void);

#endif
