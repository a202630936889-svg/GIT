#ifndef __CHASSIS_H
#define __CHASSIS_H

#include "main.h"

/* 上电自检：1 = 开机后四轮逐个点动 + 一起前进后退，用来核对极性和轮位。
 * ★ 第一次上电必须把车架空再开这个开关，确认无误后改回 0。 */
#ifndef CHASSIS_SELFTEST
#define CHASSIS_SELFTEST    0
#endif

/* 速度环输入量程：千分制，-1000..+1000 */
#define CHASSIS_FULL        1000

/* 每个控制周期（10ms）允许变化的最大量，50‰/10ms = 满量程约 200ms。
 * 限斜率是为了保护 545 减速箱：直接正反切会给齿轮一次冲击。 */
#define CHASSIS_SLEW_STEP   50

void    Chassis_Init(void);
void    Chassis_SelfTest(void);

/* 直接给四轮占空比，绕过解算，仅用于排查接线 */
void    Chassis_SetWheelRaw(uint8_t wheel, int16_t permille);

/* 麦轮逆解算：vx 前进为正，vy 右移为正，wz 逆时针为正（单位千分制） */
void    Chassis_Mix(int16_t vx, int16_t vy, int16_t wz);

/* 每 10ms 调用一次：限斜率逼近目标并写入 PWM */
void    Chassis_Update(void);

/* 立即关闭驱动使能，清掉 PWM 及限斜率状态。 */
void    Chassis_Stop(void);

/* 读取单轮限斜率后的当前输出占空比（千分制，供串口遥测打印） */
int16_t Chassis_GetOutput(uint8_t wheel);

#endif
