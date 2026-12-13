#ifndef MOTOR_RC_H
#define MOTOR_RC_H

#include <stdint.h>

#define RC_DUTY_DEFAULT          600
#define RC_DUTY_MIN              100
#define RC_DUTY_MAX              950
#define RC_DUTY_STEP              50
#define RC_SLEW_PERMILLE_PER_MS    5

void MotorRC_Init(void);
void MotorRC_Poll(void);

extern volatile uint8_t  g_rc_online;
extern volatile uint8_t  g_rc_enabled;
extern volatile uint8_t  g_rc_dir;
extern volatile int16_t  g_rc_out;
extern volatile uint16_t g_rc_duty;
extern volatile uint16_t g_rc_buttons;
extern volatile uint32_t g_rc_frames;
extern volatile uint32_t g_rc_drops;

#endif
