#include "ps2.h"

#define PS2_HALF_US     10U
#define PS2_BYTE_US     20U

#define PS2_MODE_ANALOG     0x73U
#define PS2_MODE_ANALOG_P   0x79U
#define PS2_MODE_DIGITAL    0x41U

static uint8_t s_analog = 0U;
static uint8_t s_link   = PS2_LINK_SILENT;

static void PS2_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000U);
    uint32_t guard = 0U;

    while ((DWT->CYCCNT - start) < ticks)
    {
        if (++guard > (ticks * 4U + 1000U))
        {
            break;
        }
    }
}

void PS2_Init(void)
{

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    PS2_ATT_HIGH();
    PS2_CLK_HIGH();
    PS2_CMD_HIGH();

    HAL_Delay(10U);
}

static uint8_t PS2_TransferByte(uint8_t tx)
{
    uint8_t rx = 0U;
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        if ((tx & 0x01U) != 0U)
        {
            PS2_CMD_HIGH();
        }
        else
        {
            PS2_CMD_LOW();
        }
        tx >>= 1;

        PS2_DelayUs(PS2_HALF_US);

        PS2_CLK_LOW();
        PS2_DelayUs(PS2_HALF_US);

        rx >>= 1;
        if (PS2_DAT_READ() != GPIO_PIN_RESET)
        {
            rx |= 0x80U;
        }

        PS2_CLK_HIGH();
        PS2_DelayUs(PS2_HALF_US);
    }

    return rx;
}

static uint8_t PS2_SendFrame(const uint8_t *tx, uint8_t *rx)
{
    uint8_t i;

    PS2_ATT_LOW();
    PS2_DelayUs(PS2_BYTE_US);

    for (i = 0U; i < 9U; i++)
    {
        rx[i] = PS2_TransferByte(tx[i]);
        PS2_DelayUs(PS2_BYTE_US);
    }

    PS2_ATT_HIGH();
    PS2_CMD_HIGH();

    return 0U;
}

static void PS2_ForceAnalog(void)
{
    static const uint8_t enter_cfg[9] =
        { 0x01U, 0x43U, 0x00U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U };
    static const uint8_t set_mode[9] =
        { 0x01U, 0x44U, 0x00U, 0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x00U };
    static const uint8_t exit_cfg[9] =
        { 0x01U, 0x43U, 0x00U, 0x00U, 0x5AU, 0x5AU, 0x5AU, 0x5AU, 0x5AU };

    uint8_t rx[9];

    PS2_SendFrame(enter_cfg, rx);
    HAL_Delay(2U);

    PS2_SendFrame(set_mode, rx);
    HAL_Delay(2U);

    PS2_SendFrame(exit_cfg, rx);
    HAL_Delay(2U);
}

uint8_t PS2_Read(PS2_Data_t *data)
{
    static const uint8_t tx[9] =
    {
        0x01U, 0x42U, 0x00U,
        0x00U, 0x00U, 0x00U,
        0x00U, 0x00U, 0x00U
    };

    uint8_t rx[9] = { 0U };

    if (data == 0)
    {
        return 0U;
    }

    PS2_SendFrame(tx, rx);

    if ((rx[0] != 0xFFU) ||
        ((rx[1] != PS2_MODE_DIGITAL) && (rx[1] != PS2_MODE_ANALOG) &&
         (rx[1] != PS2_MODE_ANALOG_P)) ||
        (rx[2] != 0x5AU))
    {

        if ((rx[1] == 0xFFU) && (rx[2] == 0xFFU) && (rx[3] == 0xFFU))
        {
            s_link = PS2_LINK_SILENT;
        }
        else
        {
            s_link = PS2_LINK_GARBAGE;
        }
        s_analog = 0U;
        return 0U;
    }

    s_link   = PS2_LINK_OK;
    s_analog = (rx[1] != PS2_MODE_DIGITAL) ? 1U : 0U;

    data->mode    = rx[1];
    data->buttons = (uint16_t)(~(((uint16_t)rx[4] << 8) | (uint16_t)rx[3]));

    data->right_x = rx[5];
    data->right_y = rx[6];
    data->left_x  = rx[7];
    data->left_y  = rx[8];

    return 1U;
}

uint8_t PS2_IsAnalog(void)
{
    return s_analog;
}

uint8_t PS2_GetLink(void)
{
    return s_link;
}

void PS2_SetupAnalogMode(void)
{
    uint8_t i;

    for (i = 0U; i < 3U; i++)
    {
        PS2_ForceAnalog();
        HAL_Delay(5U);
    }
}
