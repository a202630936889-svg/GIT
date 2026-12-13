#ifndef MOTOR_TEST_H
#define MOTOR_TEST_H

#include <stdint.h>

#define MOTOR_NUM               4U
#define MOTOR_DUTY_FULL         1000
#define MOTOR_DUTY_LIMIT        950

#define MOTOR_TEST_DUTY_DEFAULT 600
#define MOTOR_TEST_MODE_DEFAULT 0
#define MOTOR_TEST_AUTOSTART    1

void Motor_Init(void);
void Motor_Enable(uint8_t on);
void Motor_Set(uint8_t idx, int16_t duty);
void Motor_BrakeAll(void);
void Motor_CoastAll(void);

void MotorTest_Init(void);
void MotorTest_Poll(void);

extern volatile uint8_t  g_test_mode;
extern volatile uint8_t  g_test_mask;
extern volatile int16_t  g_test_duty;
extern volatile uint8_t  g_test_loop;
extern volatile uint8_t  g_test_cmd;
extern volatile uint8_t  g_test_state;
extern volatile uint8_t  g_test_motor;
extern volatile int16_t  g_test_out;
extern volatile uint8_t  g_pin_step;
extern volatile uint32_t g_test_rounds;

#endif
