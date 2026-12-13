#include "Motor.h"

extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim8;

/* 单轮方向极性表：+1 = 给定正值时车轮向前滚，-1 = 取反。
 * 左右两侧电机是镜像安装的，所以右侧两轮取反。
 *
 * 上电自检时的对照：
 *   · 逐个点动时有轮子倒转        -> 把对应项 ±1 反过来
 *   · "四轮一起前进"时车原地打转  -> 有一侧两项全反了
 *   · 手柄往前推车却后退          -> 四项一起反过来（或对调电机两根线） */
static const int8_t s_dir[MOTOR_NUM] =
{
    +1,   /* MOTOR_1 左前 */
    -1,   /* MOTOR_2 右前 */
    +1,   /* MOTOR_3 左后 */
    -1    /* MOTOR_4 右后 */
};

static uint8_t s_enabled = 0U;

/* 一路 H 桥的两个 IN：in1 驱动左半桥，in2 驱动右半桥 */
static void Motor_WritePair(Motor_Channel_t motor, uint16_t in1, uint16_t in2)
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

    /* 功率级先锁死，避免初始化过程中产生任何输出 */
    Motor_Disable();

    /* 8 路 20kHz PWM。高级定时器（TIM1/TIM8）必须通过 HAL_TIM_PWM_Start
     * 打开 MOE，否则引脚上一点波形都没有。 */
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim8, TIM_CHANNEL_4);

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }

    Motor_Disable();
}

void Motor_Enable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
    s_enabled = 1U;
}

void Motor_Disable(void)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_RESET);
    s_enabled = 0U;
}

uint8_t Motor_IsEnabled(void)
{
    return s_enabled;
}

void Motor_SetSigned(Motor_Channel_t motor, int16_t pwm)
{
    int32_t value;

    if ((uint8_t)motor >= MOTOR_NUM)
    {
        return;
    }

    value = (int32_t)pwm * (int32_t)s_dir[motor];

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
        Motor_WritePair(motor, (uint16_t)value, 0U);
    }
    else
    {
        Motor_WritePair(motor, 0U, (uint16_t)(-value));
    }
}

void Motor_Brake(Motor_Channel_t motor)
{
    /* 两个 IN 都为 0：左右半桥的下管同时导通，电枢被短接 -> 能耗刹车。
     * 这与 Motor_Disable() 的"高阻滑行"是两回事。 */
    Motor_WritePair(motor, 0U, 0U);
}

void Motor_BrakeAll(void)
{
    uint8_t i;

    Motor_Enable();   /* 刹车需要功率级真的在导通 */

    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }
}

void Motor_CoastAll(void)
{
    uint8_t i;

    Motor_Disable();
    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Brake((Motor_Channel_t)i);
    }
}
