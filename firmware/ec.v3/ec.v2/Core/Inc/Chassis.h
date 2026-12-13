#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"
#include "Motor.h"
#include "Remote.h"

void Chassis_Init(void);

void Chassis_Forward(void);

void Chassis_Backward(void);

void Chassis_Left(void);

void Chassis_Right(void);

void Chassis_Stop(void);

void Chassis_Control(Remote_Data_t remote);

#endif
