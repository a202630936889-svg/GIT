#include "Chassis.h"
#include "Motor.h"

static int16_t s_target[MOTOR_NUM];
static int16_t s_output[MOTOR_NUM];

static void Chassis_ClearTarget(void)
{
    uint8_t i;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        s_target[i] = 0;
    }
}

void Chassis_Init(void)
{
    uint8_t i;

    Chassis_ClearTarget();

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        s_output[i] = 0;
    }

    Motor_Init();
}

void Chassis_Mix(int16_t vx, int16_t vy, int16_t wz)
{
    int32_t w[MOTOR_NUM];
    int32_t maxabs = 0;
    uint8_t i;

    w[0] = (int32_t)vx - (int32_t)vy - (int32_t)wz;
    w[1] = (int32_t)vx + (int32_t)vy + (int32_t)wz;
    w[2] = (int32_t)vx + (int32_t)vy - (int32_t)wz;
    w[3] = (int32_t)vx - (int32_t)vy + (int32_t)wz;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        int32_t a = (w[i] < 0) ? -w[i] : w[i];

        if (a > maxabs)
        {
            maxabs = a;
        }
    }

    if (maxabs > CHASSIS_FULL)
    {
        for (i = 0U; i < MOTOR_NUM; i++)
        {
            w[i] = (w[i] * CHASSIS_FULL) / maxabs;
        }
    }

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        s_target[i] = (int16_t)w[i];
    }
}

void Chassis_Update(void)
{
    uint8_t i;
    int32_t diff;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        diff = (int32_t)s_target[i] - (int32_t)s_output[i];

        if (diff > CHASSIS_SLEW_STEP)
        {
            diff = CHASSIS_SLEW_STEP;
        }
        else if (diff < -CHASSIS_SLEW_STEP)
        {
            diff = -CHASSIS_SLEW_STEP;
        }

        s_output[i] = (int16_t)((int32_t)s_output[i] + diff);

        Motor_SetSigned((Motor_Channel_t)i, s_output[i]);
    }
}

void Chassis_SetWheelRaw(uint8_t wheel, int16_t permille)
{
    if (wheel < MOTOR_NUM)
    {
        s_target[wheel] = permille;
    }
}

int16_t Chassis_GetOutputMaxAbs(void)
{
    uint8_t i;
    int16_t a;
    int16_t maxabs = 0;

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        a = (s_output[i] < 0) ? (int16_t)(-s_output[i]) : s_output[i];

        if (a > maxabs)
        {
            maxabs = a;
        }
    }

    return maxabs;
}

#if CHASSIS_SELFTEST

void Chassis_SelfTest(void)
{
    static const int16_t raw = 400;
    uint8_t i;

    Motor_Enable();
    HAL_Delay(100U);

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Chassis_SetWheelRaw(i, raw);
        Chassis_Update();
        HAL_Delay(400U);

        Chassis_SetWheelRaw(i, 0);
        Chassis_Update();
        HAL_Delay(150U);
    }

    Chassis_Mix(400, 0, 0);
    for (i = 0U; i < 20U; i++) { Chassis_Update(); HAL_Delay(10U); }
    HAL_Delay(500U);

    Chassis_Mix(-400, 0, 0);
    for (i = 0U; i < 20U; i++) { Chassis_Update(); HAL_Delay(10U); }
    HAL_Delay(500U);

    Chassis_ClearTarget();
    for (i = 0U; i < 20U; i++) { Chassis_Update(); HAL_Delay(10U); }
    Motor_CoastAll();
}

#else

void Chassis_SelfTest(void)
{
}

#endif
