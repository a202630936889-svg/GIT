#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"
#include "Motor.h"
#include "Remote.h"

/*
 * 上电自检开关：
 *   1 = 开机后如果手柄还没连上，自动跑一遍"四个轮子逐个点动 → 一起前进 → 一起后退"，
 *       用来验证功率级、MOTOR_EN、PWM 通道和四轮方向。
 *       ★ 第一次上电务必把四个轮子架空！确认无问题后改成 0。
 *   0 = 关闭自检，上电直接等手柄。
 */
#define CHASSIS_SELFTEST   1U

void Chassis_Init(void);

/* 上电自检（阻塞式，约 3.5 秒），只在 CHASSIS_SELFTEST=1 时被调用 */
void Chassis_SelfTest(void);

void Chassis_Forward(void);
void Chassis_Backward(void);

/* 原地左转 / 原地右转（自转，不是平移） */
void Chassis_Left(void);
void Chassis_Right(void);

/* 双下管刹车：电机两端短接，能立刻停住（需要 MOTOR_EN 为高） */
void Chassis_BrakeAll(void);

/* 高阻：断开功率级，车可以自由推动（MOTOR_EN 拉低） */
void Chassis_CoastAll(void);

void Chassis_Control(Remote_Data_t remote);

#endif
