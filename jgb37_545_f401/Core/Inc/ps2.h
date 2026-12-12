#ifndef __PS2_H
#define __PS2_H

#include "main.h"

/* PB12=ATT  PB13=CLK  PB14=CMD  PB15=DAT */
#define PS2_ATT_GPIO_Port   GPIOB
#define PS2_ATT_Pin         GPIO_PIN_12

#define PS2_CLK_GPIO_Port   GPIOB
#define PS2_CLK_Pin         GPIO_PIN_13

#define PS2_CMD_GPIO_Port   GPIOB
#define PS2_CMD_Pin         GPIO_PIN_14

#define PS2_DAT_GPIO_Port   GPIOB
#define PS2_DAT_Pin         GPIO_PIN_15

#define PS2_BTN_SELECT    (1U << 0)
#define PS2_BTN_L3        (1U << 1)
#define PS2_BTN_R3        (1U << 2)
#define PS2_BTN_START     (1U << 3)
#define PS2_BTN_UP        (1U << 4)
#define PS2_BTN_RIGHT     (1U << 5)
#define PS2_BTN_DOWN      (1U << 6)
#define PS2_BTN_LEFT      (1U << 7)
#define PS2_BTN_L2        (1U << 8)
#define PS2_BTN_R2        (1U << 9)
#define PS2_BTN_L1        (1U << 10)
#define PS2_BTN_R1        (1U << 11)
#define PS2_BTN_TRIANGLE  (1U << 12)
#define PS2_BTN_CIRCLE    (1U << 13)
#define PS2_BTN_CROSS     (1U << 14)
#define PS2_BTN_SQUARE    (1U << 15)

typedef struct
{
    uint8_t  mode;
    uint16_t buttons;

    uint8_t  right_x;
    uint8_t  right_y;
    uint8_t  left_x;
    uint8_t  left_y;
} PS2_Data_t;

void PS2_Init(void);
uint8_t PS2_Read(PS2_Data_t *data);

#endif
