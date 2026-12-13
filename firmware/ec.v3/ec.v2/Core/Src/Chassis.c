#include "Chassis.h"

void Chassis_Init(void)
{
    Motor_Init();

    Chassis_Stop();
}

void Chassis_Forward(void)
{
    Motor_Forward(MOTOR_1);
    Motor_Forward(MOTOR_2);
    Motor_Forward(MOTOR_3);
    Motor_Forward(MOTOR_4);
}

void Chassis_Backward(void)
{
    Motor_Backward(MOTOR_1);
    Motor_Backward(MOTOR_2);
    Motor_Backward(MOTOR_3);
    Motor_Backward(MOTOR_4);
}

void Chassis_Left(void)
{
    Motor_Backward(MOTOR_1);
    Motor_Forward(MOTOR_2);

    Motor_Forward(MOTOR_3);
    Motor_Backward(MOTOR_4);
}

void Chassis_Right(void)
{
    Motor_Forward(MOTOR_1);
    Motor_Backward(MOTOR_2);

    Motor_Backward(MOTOR_3);
    Motor_Forward(MOTOR_4);
}

void Chassis_Stop(void)
{
    Motor_Stop(MOTOR_1);
    Motor_Stop(MOTOR_2);
    Motor_Stop(MOTOR_3);
    Motor_Stop(MOTOR_4);
}

void Chassis_Control(Remote_Data_t remote)
{
    if (!remote.connected)
    {
        Chassis_Stop();

        Motor_Disable();

        return;
    }

    /*
     * 基础手动控制：
     * 一次只执行一个方向指令。
     */

    if (remote.button.up)
    {
        Chassis_Forward();
    }
    else if (remote.button.down)
    {
        Chassis_Backward();
    }
    else if (remote.button.left)
    {
        Chassis_Left();
    }
    else if (remote.button.right)
    {
        Chassis_Right();
    }
    else
    {
        Chassis_Stop();
    }

    /*
     * 连接有效后暂时不自动解锁。
     * 需要通过独立的人工确认步骤解锁。
     */
}