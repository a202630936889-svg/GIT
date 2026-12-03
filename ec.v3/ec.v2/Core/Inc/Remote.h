#ifndef __REMOTE_H
#define __REMOTE_H

#include "main.h"
#include "PS2.h"

typedef struct
{
    uint8_t up;
    uint8_t down;
    uint8_t left;
    uint8_t right;

    uint8_t start;
    uint8_t select;

    uint8_t triangle;
    uint8_t circle;
    uint8_t cross;
    uint8_t square;

    uint8_t L1;
    uint8_t L2;
    uint8_t R1;
    uint8_t R2;

} Remote_Button_t;

typedef struct
{
    uint8_t left_x;
    uint8_t left_y;

    uint8_t right_x;
    uint8_t right_y;

} Remote_Joystick_t;

typedef struct
{
    Remote_Button_t button;
    Remote_Joystick_t joystick;

    uint8_t connected;

} Remote_Data_t;

void Remote_Init(void);

void Remote_Update(void);

Remote_Data_t Remote_GetData(void);

#endif
