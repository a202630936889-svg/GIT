#include "Chassis.h"
#include "Motor.h"

/* 轮位索引与 Motor_Channel_t 一致：
 *   0 = M1 左前 FL   1 = M2 右前 FR   2 = M3 左后 RL   3 = M4 右后 RR */

static int16_t s_target[MOTOR_NUM];   /* 解算出的目标占空比（千分制） */
static int16_t s_output[MOTOR_NUM];   /* 限斜率后的实际输出 */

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

    Motor_Init();     /* 内部保持 MOTOR_EN 为低 */
}

/* ------------------------------------------------------------------ */
/* X 型麦轮逆运动学                                                    */
/*                                                                     */
/*   w_FL = vx - vy - wz                                               */
/*   w_FR = vx + vy + wz                                               */
/*   w_RL = vx + vy - wz                                               */
/*   w_RR = vx - vy + wz                                               */
/*                                                                     */
/* 纯前进     四轮等速同向                                             */
/* 纯右移     FL/RR 反转，FR/RL 正转                                   */
/* 纯逆时针   FL/RL 反转，FR/RR 正转                                   */
/* ------------------------------------------------------------------ */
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

    /* 三个轴同时打满时单个轮子会到 3000‰，等比压缩保住方向不变形 */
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

int16_t Chassis_GetOutput(uint8_t wheel)
{
    if (wheel >= MOTOR_NUM)
    {
        return 0;
    }

    return s_output[wheel];
}

void Chassis_Stop(void)
{
    uint8_t i;

    Motor_CoastAll();
    Chassis_ClearTarget();
    for (i = 0U; i < MOTOR_NUM; i++)
    {
        s_output[i] = 0;
    }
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
