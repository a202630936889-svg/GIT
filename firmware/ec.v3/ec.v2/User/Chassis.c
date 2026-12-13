#include "Chassis.h"

/* 急停时"先刹车、再断电"的过渡时间（ms）。
 * 直接拉低 MOTOR_EN 会让车继续滑行，所以先保持刹车把车停住。 */
#define CHASSIS_BRAKE_HOLD_MS   300U

static uint8_t  s_armed = 0U;                 /* 0 = 未解锁 */
static uint32_t s_brake_hold_until = 0U;      /* 刹停过渡的结束时刻 */

/* 轮位索引：M1 左前 / M2 右前 / M3 左后 / M4 右后 */
static const Motor_Channel_t s_wheel[4] =
{
    MOTOR_1, MOTOR_2, MOTOR_3, MOTOR_4
};

/* 刹停过渡期内保持刹车，过渡结束后断开功率级（可推动） */
static void Chassis_HoldStop(void)
{
    if ((int32_t)(HAL_GetTick() - s_brake_hold_until) < 0)
    {
        Chassis_BrakeAll();
    }
    else
    {
        Chassis_CoastAll();
    }
}

void Chassis_Init(void)
{
    s_armed = 0U;
    s_brake_hold_until = 0U;

    /* 内部会启动 8 路 PWM，并把 MOTOR_EN 保持在低电平（功率级高阻） */
    Motor_Init();
}

/* ------------------------------------------------------------------ */
/* 运动：四轮同向 / 原地自转                                            */
/* ------------------------------------------------------------------ */

void Chassis_Forward(void)
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        Motor_Forward(s_wheel[i]);
    }
}

void Chassis_Backward(void)
{
    uint8_t i;

    for (i = 0U; i < 4U; i++)
    {
        Motor_Reverse(s_wheel[i]);
    }
}

void Chassis_Left(void)
{
    /* 原地左转（逆时针，车头向左）：
     * 左侧两个轮子后退、右侧两个轮子前进 */
    Motor_Reverse(MOTOR_1);
    Motor_Forward(MOTOR_2);

    Motor_Reverse(MOTOR_3);
    Motor_Forward(MOTOR_4);
}

void Chassis_Right(void)
{
    /* 原地右转（顺时针，车头向右） */
    Motor_Forward(MOTOR_1);
    Motor_Reverse(MOTOR_2);

    Motor_Forward(MOTOR_3);
    Motor_Reverse(MOTOR_4);
}

/* ------------------------------------------------------------------ */
/* 停止：刹车 / 滑行                                                    */
/* ------------------------------------------------------------------ */

void Chassis_BrakeAll(void)
{
    uint8_t i;

    /* 刹车必须是"MOTOR_EN 高 + 两路 CCR 都为 0"，所以先使能功率级 */
    Motor_Enable();

    for (i = 0U; i < 4U; i++)
    {
        Motor_Brake(s_wheel[i]);
    }
}

void Chassis_CoastAll(void)
{
    uint8_t i;

    /* 先把比较值清零，再断开功率级，避免下次使能瞬间有残留占空比 */
    for (i = 0U; i < 4U; i++)
    {
        Motor_Brake(s_wheel[i]);
    }

    Motor_Disable();
}

/* ------------------------------------------------------------------ */
/* 上电自检                                                            */
/* ------------------------------------------------------------------ */

void Chassis_SelfTest(void)
{
    uint8_t i;

    Motor_Enable();
    HAL_Delay(100U);

    /* 第一步：逐个轮子点动 0.4s —— 用来看清"哪个通道对应哪个轮子、转向对不对" */
    for (i = 0U; i < 4U; i++)
    {
        Motor_Forward(s_wheel[i]);
        HAL_Delay(400U);
        Motor_Brake(s_wheel[i]);
        HAL_Delay(150U);
    }

    /* 第二步：四个一起前进 0.7s —— 车应该直着往前，不能打转 */
    Chassis_Forward();
    HAL_Delay(700U);
    Chassis_BrakeAll();
    HAL_Delay(400U);

    /* 第三步：四个一起后退 0.7s —— 车应该直着往后 */
    Chassis_Backward();
    HAL_Delay(700U);
    Chassis_BrakeAll();
    HAL_Delay(300U);

    /* 自检结束：断电，把控制权交回手柄 */
    Chassis_CoastAll();
}

/* ------------------------------------------------------------------ */
/* 手柄控制状态机                                                       */
/* ------------------------------------------------------------------ */

void Chassis_Control(Remote_Data_t remote)
{
    /* 1. 手柄断连 / SELECT 急停：立刻停止，并锁定 */
    if ((remote.connected == 0U) || (remote.button.select != 0U))
    {
        if (s_armed != 0U)
        {
            /* 刚才还在跑：先刹车 300ms 把车停住，再断电 */
            s_brake_hold_until = HAL_GetTick() + CHASSIS_BRAKE_HOLD_MS;
            s_armed = 0U;
        }

        Chassis_HoldStop();
        return;
    }

    /* 2. START：解锁。
     *    要求此时没按方向键，避免解锁的瞬间车就冲出去 */
    if ((remote.button.start != 0U) &&
        (remote.button.up == 0U) &&
        (remote.button.down == 0U) &&
        (remote.button.left == 0U) &&
        (remote.button.right == 0U))
    {
        s_armed = 1U;
        s_brake_hold_until = 0U;

        Chassis_BrakeAll();     /* 解锁后先刹住，等按方向键再走 */
        return;
    }

    /* 3. 未解锁：功率级高阻（板载 LED_EN 灭），车可以推动 */
    if (s_armed == 0U)
    {
        Chassis_HoldStop();
        return;
    }

    /* 4. 已解锁：有键就走，松手立刻刹停 */
    if (remote.button.up != 0U)
    {
        Chassis_Forward();
    }
    else if (remote.button.down != 0U)
    {
        Chassis_Backward();
    }
    else if (remote.button.left != 0U)
    {
        Chassis_Left();
    }
    else if (remote.button.right != 0U)
    {
        Chassis_Right();
    }
    else
    {
        Chassis_BrakeAll();
    }
}
