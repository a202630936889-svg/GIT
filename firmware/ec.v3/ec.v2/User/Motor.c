#include "Motor.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;

#define MOTOR_EN_GPIO_Port GPIOD
#define MOTOR_EN_Pin       GPIO_PIN_3

/*
 * ★★★ 单轮方向极性表（第一次上电必须核对）★★★
 *
 *   +1 = 给"正转"时车轮向前滚；-1 = 取反。
 *   左右两侧电机是镜像安装的，所以通常右侧两个轮子要取反。
 *
 *   自检时的现象 → 怎么改：
 *     · 四个轮子逐个点动时，某个轮子倒着转 → 把这一项 ±1 反过来
 *     · "四个一起前进"那一步车原地打转 → 有一侧的符号全反了
 *     · 手柄按 ↑ 车往后走 → 把四项全部反过来（或反过来接电机线）
 */
static const int8_t s_motor_dir[4] =
{
    +1,   /* MOTOR_1 左前 FL */
    -1,   /* MOTOR_2 右前 FR */
    +1,   /* MOTOR_3 左后 RL */
    -1    /* MOTOR_4 右后 RR */
};

/* 当前占空比，单位是 CCR 计数（200 = 20%） */
static uint16_t s_pwm = 200U;

/* 往一路 H 桥的两个输入脚写比较值：in1 -> 左半桥，in2 -> 右半桥 */
static void Motor_SetCompare(
    Motor_Channel_t motor,
    uint16_t in1,
    uint16_t in2)
{
    switch (motor)
    {
        case MOTOR_1:

            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, in1);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, in2);

            break;

        case MOTOR_2:

            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_3, in1);
            __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_4, in2);

            break;

        case MOTOR_3:

            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_1, in1);
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_2, in2);

            break;

        case MOTOR_4:

            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_3, in1);
            __HAL_TIM_SET_COMPARE(&htim8, TIM_CHANNEL_4, in2);

            break;

        default:
            break;
    }
}

void Motor_Init(void)
{
    uint8_t i;

    /* 1. 先把功率级锁死（EN=0 → 16 颗 MOS 全关，板载红灯 LED_EN 灭） */
    Motor_Disable();

    /* 2. 启动 TIM1 / TIM8 共 8 路 20kHz PWM 通道
     *    （HAL_TIM_PWM_Start 内部会自动打开高级定时器的 MOE，
     *      没有它 PE/PC 上一点波形都没有） */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

    /* 3. 四路比较值归零，避免一使能就暴冲 */
    for (i = 0U; i < 4U; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }

    s_pwm = 200U;

    /* 4. 初始化结束仍然保持锁定，等上层决定什么时候解锁 */
    Motor_Disable();
}

void Motor_Enable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
}

void Motor_Disable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
}

void Motor_Forward(Motor_Channel_t motor)
{
    Motor_SetSigned(motor, (int16_t)s_pwm);
}

void Motor_Reverse(Motor_Channel_t motor)
{
    Motor_SetSigned(motor, -(int16_t)s_pwm);
}

void Motor_Brake(Motor_Channel_t motor)
{
    /* 两路都写 0：左右半桥的下管同时导通，电机两端短接 → 能耗刹车
     * （注意：这与 Motor_Disable() 的"高阻滑行"不一样） */
    Motor_SetCompare(motor, 0U, 0U);
}

void Motor_SetSigned(Motor_Channel_t motor, int16_t pwm)
{
    int32_t value = (int32_t)pwm * (int32_t)s_motor_dir[motor];

    /* 95% 硬限幅，任何人调用都越不过去 */
    if (value > (int32_t)MOTOR_PWM_MAX)
    {
        value = (int32_t)MOTOR_PWM_MAX;
    }
    else if (value < -(int32_t)MOTOR_PWM_MAX)
    {
        value = -(int32_t)MOTOR_PWM_MAX;
    }

    if (value >= 0)
    {
        Motor_SetCompare(motor, (uint16_t)value, 0U);
    }
    else
    {
        Motor_SetCompare(motor, 0U, (uint16_t)(-value));
    }
}

void Motor_SetDuty(uint8_t percent)
{
    if (percent > 95U)
    {
        percent = 95U;      /* 自举电容补电要求：最高 95% */
    }

    s_pwm = (uint16_t)percent * 10U;
}

uint8_t Motor_GetDuty(void)
{
    return (uint8_t)(s_pwm / 10U);
}
