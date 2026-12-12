#include "motor_test.h"
#include "main.h"
#include "tim.h"

typedef struct
{
    TIM_HandleTypeDef *htim;
    uint32_t ch_in1;
    uint32_t ch_in2;
} MotorHw_t;

static const MotorHw_t s_motor_hw[MOTOR_NUM] =
{
    { &htim3, TIM_CHANNEL_1, TIM_CHANNEL_2 },
    { &htim3, TIM_CHANNEL_3, TIM_CHANNEL_4 },
    { &htim4, TIM_CHANNEL_1, TIM_CHANNEL_2 },
    { &htim4, TIM_CHANNEL_3, TIM_CHANNEL_4 },
};

static uint32_t Motor_PermilleToCcr(TIM_HandleTypeDef *htim, int16_t permille)
{
    uint32_t arr = __HAL_TIM_GET_AUTORELOAD(htim);
    return ((uint32_t)permille * (arr + 1U)) / (uint32_t)MOTOR_DUTY_FULL;
}

void Motor_Enable(uint8_t on)
{
    HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_Set(uint8_t idx, int16_t duty)
{
    const MotorHw_t *m;
    uint32_t ccr;

    if (idx >= MOTOR_NUM)
    {
        return;
    }
    m = &s_motor_hw[idx];

    if (duty >  MOTOR_DUTY_LIMIT) { duty =  MOTOR_DUTY_LIMIT; }
    if (duty < -MOTOR_DUTY_LIMIT) { duty = -MOTOR_DUTY_LIMIT; }

    if (duty > 0)
    {
        ccr = Motor_PermilleToCcr(m->htim, duty);
        __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, 0U);
        __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, ccr);
    }
    else if (duty < 0)
    {
        ccr = Motor_PermilleToCcr(m->htim, (int16_t)(-duty));
        __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, ccr);
    }
    else
    {
        __HAL_TIM_SET_COMPARE(m->htim, m->ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(m->htim, m->ch_in2, 0U);
    }
}

void Motor_BrakeAll(void)
{
    uint8_t i;
    for (i = 0U; i < MOTOR_NUM; i++)
    {
        Motor_Set(i, 0);
    }
}

void Motor_CoastAll(void)
{
    Motor_BrakeAll();
    Motor_Enable(0U);
}

void Motor_Init(void)
{
    uint8_t i;

    Motor_Enable(0U);
    for (i = 0U; i < MOTOR_NUM; i++)
    {
        __HAL_TIM_SET_COMPARE(s_motor_hw[i].htim, s_motor_hw[i].ch_in1, 0U);
        __HAL_TIM_SET_COMPARE(s_motor_hw[i].htim, s_motor_hw[i].ch_in2, 0U);
        HAL_TIM_PWM_Start(s_motor_hw[i].htim, s_motor_hw[i].ch_in1);
        HAL_TIM_PWM_Start(s_motor_hw[i].htim, s_motor_hw[i].ch_in2);
    }
}

static void Motor_PinHighOnly(uint8_t k)
{
    uint8_t i;
    for (i = 0U; i < MOTOR_NUM; i++)
    {
        TIM_HandleTypeDef *h = s_motor_hw[i].htim;
        uint32_t full = __HAL_TIM_GET_AUTORELOAD(h) + 1U;
        __HAL_TIM_SET_COMPARE(h, s_motor_hw[i].ch_in1, ((uint8_t)(i * 2U)      == k) ? full : 0U);
        __HAL_TIM_SET_COMPARE(h, s_motor_hw[i].ch_in2, ((uint8_t)(i * 2U + 1U) == k) ? full : 0U);
    }
}

typedef enum { RAMP_UP, HOLD, RAMP_DOWN, BRAKE } PhaseType_t;

typedef struct
{
    int8_t      dir;
    PhaseType_t type;
    uint16_t    ms;
} Phase_t;

static const Phase_t s_phases[] =
{
    { +1, RAMP_UP,   300U },
    { +1, HOLD,     2000U },
    { +1, RAMP_DOWN, 300U },
    {  0, BRAKE,     500U },
    { -1, RAMP_UP,   300U },
    { -1, HOLD,     2000U },
    { -1, RAMP_DOWN, 300U },
    {  0, BRAKE,    1000U },
};
#define PHASE_NUM        (sizeof(s_phases) / sizeof(s_phases[0]))

#define PRECHARGE_MS     200U
#define PIN_STEP_MS      3000U
#define PIN_STEP_NUM     9U
#define AUTOSTART_MS     2000U
#define KEY_DEBOUNCE_MS  20U
#define LED_IDLE_MS      500U
#define LED_FLASH_MS     200U
#define LED_CODE_MS      2400U

volatile uint8_t  g_test_mode   = MOTOR_TEST_MODE_DEFAULT;
volatile uint8_t  g_test_mask   = 0x01U;
volatile int16_t  g_test_duty   = MOTOR_TEST_DUTY_DEFAULT;
volatile uint8_t  g_test_loop   = MOTOR_TEST_AUTOSTART;
volatile uint8_t  g_test_cmd    = 0U;
volatile uint8_t  g_test_state  = 0U;
volatile uint8_t  g_test_motor  = 0U;
volatile int16_t  g_test_out    = 0;
volatile uint8_t  g_pin_step    = 0U;
volatile uint32_t g_test_rounds = 0U;

static uint8_t  s_mode;
static uint8_t  s_motor_idx;
static uint8_t  s_phase_idx;
static uint32_t s_phase_start;
static uint32_t s_last_tick;
static uint32_t s_led_tick;
static uint32_t s_boot_tick;
static uint8_t  s_key_stable = 1U;
static uint8_t  s_key_cnt;
static uint8_t  s_autostart_pending = MOTOR_TEST_AUTOSTART;

static uint8_t Key_Pressed(void)
{
    uint8_t raw = (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_SET) ? 1U : 0U;

    if (raw == s_key_stable)
    {
        s_key_cnt = 0U;
        return 0U;
    }
    if (++s_key_cnt < KEY_DEBOUNCE_MS)
    {
        return 0U;
    }
    s_key_cnt    = 0U;
    s_key_stable = raw;
    return (raw == 0U) ? 1U : 0U;
}

static void Test_Stop(void)
{
    Motor_CoastAll();
    g_test_state = 0U;
    g_test_motor = 0U;
    g_test_out   = 0;
    g_pin_step   = 0U;
}

static uint8_t Test_NextMotor(uint8_t idx)
{
    while ((idx < MOTOR_NUM) && ((g_test_mask & (1U << idx)) == 0U))
    {
        idx++;
    }
    return idx;
}

static void Test_Start(uint32_t now)
{
    s_mode        = g_test_mode;
    s_phase_start = now;
    s_led_tick    = now;

    if (s_mode == 1U)
    {
        Motor_BrakeAll();
        Motor_Enable(1U);
        g_pin_step   = 0U;
        g_test_state = 1U;
        return;
    }

    s_motor_idx = Test_NextMotor(0U);
    if (s_motor_idx >= MOTOR_NUM)
    {
        return;
    }
    Motor_BrakeAll();
    Motor_Enable(1U);
    s_phase_idx  = 0xFFU;
    g_test_state = 1U;
    g_test_motor = (uint8_t)(s_motor_idx + 1U);
}

static void Test_Finish(uint32_t now)
{
    g_test_rounds++;
    Test_Stop();
    if (g_test_loop != 0U)
    {
        Test_Start(now);
    }
}

static void PinCheck_Step(uint32_t now)
{
    if ((now - s_phase_start) < PIN_STEP_MS)
    {
        return;
    }
    s_phase_start = now;
    g_pin_step++;
    if (g_pin_step >= PIN_STEP_NUM)
    {
        Test_Finish(now);
        return;
    }
    Motor_Enable(0U);
    Motor_PinHighOnly((uint8_t)(g_pin_step - 1U));
}

static void Spin_Step(uint32_t now)
{
    uint32_t elapsed = now - s_phase_start;
    int32_t  hold    = g_test_duty;
    int32_t  out     = 0;
    const Phase_t *p;

    if (hold < 50)                { hold = 50; }
    if (hold > MOTOR_DUTY_LIMIT)  { hold = MOTOR_DUTY_LIMIT; }

    if (s_phase_idx == 0xFFU)
    {
        if (elapsed >= PRECHARGE_MS)
        {
            s_phase_idx   = 0U;
            s_phase_start = now;
        }
        return;
    }

    p = &s_phases[s_phase_idx];
    if (elapsed >= p->ms)
    {
        s_phase_idx++;
        s_phase_start = now;
        if (s_phase_idx >= PHASE_NUM)
        {
            Motor_Set(s_motor_idx, 0);
            s_motor_idx = Test_NextMotor((uint8_t)(s_motor_idx + 1U));
            if (s_motor_idx >= MOTOR_NUM)
            {
                Test_Finish(now);
                return;
            }
            s_phase_idx  = 0U;
            g_test_motor = (uint8_t)(s_motor_idx + 1U);
        }
        return;
    }

    switch (p->type)
    {
    case RAMP_UP:   out = hold * (int32_t)elapsed / (int32_t)p->ms;        break;
    case HOLD:      out = hold;                                            break;
    case RAMP_DOWN: out = hold - hold * (int32_t)elapsed / (int32_t)p->ms; break;
    default:        out = 0;                                               break;
    }
    out *= p->dir;

    g_test_out = (int16_t)out;
    Motor_Set(s_motor_idx, (int16_t)out);
}

static void Led_Write(uint8_t on)
{
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void Led_Code(uint32_t now, uint8_t n)
{
    uint32_t t = (now - s_led_tick) % LED_CODE_MS;

    if (n == 0U)
    {
        Led_Write(1U);
        return;
    }
    if (t < (uint32_t)n * 2U * LED_FLASH_MS)
    {
        Led_Write(((t / LED_FLASH_MS) % 2U) == 0U ? 1U : 0U);
    }
    else
    {
        Led_Write(0U);
    }
}

static void Led_Update(uint32_t now)
{
    if (g_test_state == 0U)
    {
        if ((now - s_led_tick) >= LED_IDLE_MS)
        {
            s_led_tick = now;
            HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
        }
    }
    else if (s_mode == 1U)
    {
        Led_Code(now, g_pin_step);
    }
    else
    {
        Led_Code(now, g_test_motor);
    }
}

void MotorTest_Init(void)
{
    Motor_Init();
    s_last_tick = HAL_GetTick();
    s_led_tick  = s_last_tick;
    s_boot_tick = s_last_tick;
}

void MotorTest_Poll(void)
{
    uint32_t now = HAL_GetTick();
    uint8_t  pressed;
    uint8_t  cmd;

    if (now == s_last_tick)
    {
        return;
    }
    s_last_tick = now;

    pressed    = Key_Pressed();
    cmd        = g_test_cmd;
    g_test_cmd = 0U;

    if ((s_autostart_pending != 0U) && ((now - s_boot_tick) >= AUTOSTART_MS))
    {
        s_autostart_pending = 0U;
        if (g_test_state == 0U)
        {
            cmd = 1U;
        }
    }

    if (g_test_state == 0U)
    {
        if (pressed || (cmd == 1U))
        {
            Test_Start(now);
        }
    }
    else
    {
        if (pressed || (cmd == 2U))
        {
            s_autostart_pending = 0U;
            g_test_loop = 0U;
            Test_Stop();
        }
        else if (s_mode == 1U)
        {
            PinCheck_Step(now);
        }
        else
        {
            Spin_Step(now);
        }
    }

    Led_Update(now);
}
