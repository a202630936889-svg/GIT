#include "Remote.h"

static Remote_Data_t remote_data;

static uint32_t last_valid_tick = 0;

void Remote_Init(void)
{
    PS2_Init();

    remote_data.connected = 0;

    last_valid_tick = HAL_GetTick();
}

void Remote_Update(void)
{
    PS2_Data_t ps2;

    if (PS2_Read(&ps2))
    {
        last_valid_tick = HAL_GetTick();

        remote_data.connected = 1;

        remote_data.button.select = !(ps2.button1 & 0x01);
        remote_data.button.start  = !(ps2.button1 & 0x08);

        remote_data.button.up     = !(ps2.button1 & 0x10);
        remote_data.button.right  = !(ps2.button1 & 0x20);
        remote_data.button.down   = !(ps2.button1 & 0x40);
        remote_data.button.left   = !(ps2.button1 & 0x80);

        remote_data.button.L2 = !(ps2.button2 & 0x01);
        remote_data.button.R2 = !(ps2.button2 & 0x02);
        remote_data.button.L1 = !(ps2.button2 & 0x04);
        remote_data.button.R1 = !(ps2.button2 & 0x08);

        remote_data.button.triangle = !(ps2.button2 & 0x10);
        remote_data.button.circle   = !(ps2.button2 & 0x20);
        remote_data.button.cross    = !(ps2.button2 & 0x40);
        remote_data.button.square   = !(ps2.button2 & 0x80);

        remote_data.joystick.left_x = ps2.left_x;
        remote_data.joystick.left_y = ps2.left_y;

        remote_data.joystick.right_x = ps2.right_x;
        remote_data.joystick.right_y = ps2.right_y;
    }

    if (HAL_GetTick() - last_valid_tick > 100)
    {
        remote_data.connected = 0;
    }
}

Remote_Data_t Remote_GetData(void)
{
    return remote_data;
}
