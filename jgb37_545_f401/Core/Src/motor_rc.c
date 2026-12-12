#include "motor_rc.h"
#include "motor_test.h"
#include "ps2.h"
#include "main.h"

#define RC_MOTOR_IDX       0U
#define RC_READ_MS         10U
#define RC_OFFLINE_FRAMES  20U

#define LED_FAST_MS        100U
#define LED_SLOW_MS        400U

volatile uint8_t  g_rc_online  = 0U;
volatile uint8_t  g_rc_enabled = 1U;
volatile uint8_t  g_rc_dir     = 0U;
volatile int16_t  g_rc_out     = 0;
volatile uint16_t g_rc_duty    = RC_DUTY_DEFAULT;
volatile uint16_t g_rc_buttons = 0U;
volatile uint32_t g_rc_frames  = 0U;
volatile uint32_t g_rc_drops   = 0U;

static uint16_t s_btn_prev;
static uint8_t  s_fail_cnt;
static uint8_t  s_en_applied;
static int16_t  s_target;
static int16_t  s_out;
static uint32_t s_read_tick;
static uint32_t s_slew_tick;
static uint32_t s_led_tick;

static void Led_Write(uint8_t on)
{
    HAL_GPIO_WritePin(LED_GPIO_Port, LED_Pin, on ? GPIO_PIN_RESET : GPIO_PIN_SET);
}

static void Rc_SetEnabled(uint8_t on)
{
    if (on != 0U)
    {
        Motor_BrakeAll();
        Motor_Enable(1U);
    }
    else
    {
        Motor_Set(RC_MOTOR_IDX, 0);
        Motor_Enable(0U);
    }
    s_en_applied = on;
}

static void Rc_Resume(uint32_t now)
{
    s_out      = 0;
    s_target   = 0;
    s_slew_tick = now;

    if (g_rc_enabled != 0U)
    {
        Rc_SetEnabled(1U);
    }
    else
    {
        Rc_SetEnabled(0U);
    }
}

void MotorRC_Init(void)
{
    Motor_Init();
    PS2_Init();

    s_btn_prev  = 0U;
    s_fail_cnt  = 0U;
    s_target    = 0;
    s_out       = 0;
    s_read_tick = HAL_GetTick();
    s_slew_tick = s_read_tick;
    s_led_tick  = s_read_tick;

    Rc_SetEnabled((g_rc_enabled != 0U) ? 1U : 0U);
}

static void Rc_HandleFrame(const PS2_Data_t *d, uint32_t now)
{
    uint16_t btn = d->buttons;
    uint16_t edge = (uint16_t)(btn & (uint16_t)(~s_btn_prev));
    uint8_t  fwd;
    uint8_t  rev;

    s_btn_prev = btn;
    g_rc_buttons = btn;
    g_rc_frames++;

    if (g_rc_online == 0U)
    {
        g_rc_online = 1U;
        Rc_Resume(now);
    }
    s_fail_cnt = 0U;

    if ((edge & PS2_BTN_R1) != 0U)
    {
        if ((uint16_t)(g_rc_duty + RC_DUTY_STEP) <= RC_DUTY_MAX)
        {
            g_rc_duty = (uint16_t)(g_rc_duty + RC_DUTY_STEP);
        }
        else
        {
            g_rc_duty = RC_DUTY_MAX;
        }
    }
    if ((edge & PS2_BTN_L1) != 0U)
    {
        if (g_rc_duty > (uint16_t)RC_DUTY_MIN)
        {
            g_rc_duty = (uint16_t)(g_rc_duty - RC_DUTY_STEP);
        }
        if (g_rc_duty < (uint16_t)RC_DUTY_MIN)
        {
            g_rc_duty = RC_DUTY_MIN;
        }
    }
    if ((edge & PS2_BTN_SELECT) != 0U)
    {
        g_rc_duty = RC_DUTY_DEFAULT;
    }

    if ((edge & PS2_BTN_START) != 0U)
    {
        g_rc_enabled = (g_rc_enabled != 0U) ? 0U : 1U;
        Rc_Resume(now);
    }

    fwd = ((btn & (PS2_BTN_UP | PS2_BTN_TRIANGLE)) != 0U) ? 1U : 0U;
    rev = ((btn & (PS2_BTN_DOWN | PS2_BTN_CROSS)) != 0U) ? 1U : 0U;

    if (g_rc_enabled == 0U)
    {
        s_target  = 0;
        g_rc_dir  = 0U;
    }
    else if ((fwd != 0U) && (rev == 0U))
    {
        s_target = (int16_t)g_rc_duty;
        g_rc_dir = 1U;
    }
    else if ((rev != 0U) && (fwd == 0U))
    {
        s_target = (int16_t)(-(int16_t)g_rc_duty);
        g_rc_dir = 2U;
    }
    else
    {
        s_target = 0;
        g_rc_dir = 0U;
    }

    if (g_rc_enabled == 0U && s_en_applied != 0U)
    {
        Rc_SetEnabled(0U);
    }
    else if (g_rc_enabled != 0U && s_en_applied == 0U)
    {
        Rc_SetEnabled(1U);
        s_out = 0;
    }
}

static void Rc_Slew(uint32_t now)
{
    int32_t dt = (int32_t)(now - s_slew_tick);
    int32_t step;

    if (dt <= 0)
    {
        return;
    }
    if (dt > 100)
    {
        dt = 100;
    }
    s_slew_tick = now;

    if (s_out == s_target)
    {
        return;
    }

    step = dt * RC_SLEW_PERMILLE_PER_MS;
    if (step < 1)
    {
        step = 1;
    }

    if (s_out < s_target)
    {
        s_out = (int16_t)((s_out + step > s_target) ? s_target : (s_out + step));
    }
    else
    {
        s_out = (int16_t)((s_out - step < s_target) ? s_target : (s_out - step));
    }

    g_rc_out = s_out;
    Motor_Set(RC_MOTOR_IDX, s_out);
}

static void Rc_Led(uint32_t now)
{
    uint32_t period;

    if (g_rc_online == 0U)
    {
        period = LED_FAST_MS;
    }
    else if (g_rc_enabled == 0U)
    {
        period = LED_SLOW_MS;
    }
    else if (s_out != 0)
    {
        Led_Write(1U);
        return;
    }
    else
    {
        Led_Write(0U);
        return;
    }

    if ((now - s_led_tick) >= period)
    {
        s_led_tick = now;
        HAL_GPIO_TogglePin(LED_GPIO_Port, LED_Pin);
    }
}

void MotorRC_Poll(void)
{
    uint32_t now = HAL_GetTick();
    PS2_Data_t d;

    Rc_Slew(now);

    if ((now - s_read_tick) >= RC_READ_MS)
    {
        s_read_tick = now;

        if (PS2_Read(&d) != 0U)
        {
            Rc_HandleFrame(&d, now);
        }
        else
        {
            g_rc_drops++;
            if (s_fail_cnt < 0xFFU)
            {
                s_fail_cnt++;
            }
            if (s_fail_cnt >= RC_OFFLINE_FRAMES)
            {
                g_rc_online = 0U;
                s_target    = 0;
                s_out       = 0;
                g_rc_out    = 0;
                g_rc_dir    = 0U;
                if (s_en_applied != 0U)
                {
                    Rc_SetEnabled(0U);
                }
            }
        }
    }

    Rc_Led(now);
}
