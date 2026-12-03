#ifndef __PS2_H
#define __PS2_H

#include "main.h"

typedef struct
{
    uint8_t mode;

    uint8_t button1;
    uint8_t button2;

    uint8_t right_x;
    uint8_t right_y;

    uint8_t left_x;
    uint8_t left_y;

} PS2_Data_t;

void PS2_Init(void);

uint8_t PS2_Read(PS2_Data_t *data);

#endif
