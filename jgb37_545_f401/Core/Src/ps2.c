#include "ps2.h"

#define PS2_CLK_HIGH() HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_SET)
#define PS2_CLK_LOW()  HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_RESET)

#define PS2_CMD_HIGH() HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_SET)
#define PS2_CMD_LOW()  HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_RESET)

#define PS2_ATT_HIGH() HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_SET)
#define PS2_ATT_LOW()  HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_RESET)

#define PS2_DAT_READ() HAL_GPIO_ReadPin(PS2_DAT_GPIO_Port, PS2_DAT_Pin)

#define PS2_HALF_US 10U
#define PS2_BYTE_US 20U

volatile uint8_t  g_ps2_raw[9];
volatile uint32_t g_ps2_ok_cnt  = 0U;
volatile uint32_t g_ps2_err_cnt = 0U;

static uint32_t s_ticks_per_us = 1U;

static void PS2_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    s_ticks_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;

    if (s_ticks_per_us == 0U)
    {
        s_ticks_per_us = 1U;
    }
}

static void PS2_DelayUs(uint32_t us)
{
    uint32_t start  = DWT->CYCCNT;
    uint32_t target = us * s_ticks_per_us;
    uint32_t guard  = target;

    while (((DWT->CYCCNT - start) < target) && (guard > 0U))
    {
        guard--;
    }
}

static uint8_t PS2_TransferByte(uint8_t send_data)
{
    uint8_t receive_data = 0U;
    uint8_t i;

    for (i = 0U; i < 8U; i++)
    {
        if ((send_data & (uint8_t)(1U << i)) != 0U)
        {
            PS2_CMD_HIGH();
        }
        else
        {
            PS2_CMD_LOW();
        }

        PS2_DelayUs(PS2_HALF_US);

        PS2_CLK_LOW();
        PS2_DelayUs(PS2_HALF_US);

        if (PS2_DAT_READ() == GPIO_PIN_SET)
        {
            receive_data |= (uint8_t)(1U << i);
        }

        PS2_CLK_HIGH();
        PS2_DelayUs(PS2_HALF_US);
    }

    return receive_data;
}

static void PS2_GpioInit(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_SET);

    GPIO_InitStruct.Pin   = PS2_ATT_Pin | PS2_CLK_Pin | PS2_CMD_Pin;
    GPIO_InitStruct.Mode  = GPIO_MODE_OUTPUT_PP;
    GPIO_InitStruct.Pull  = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    GPIO_InitStruct.Pin  = PS2_DAT_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

    for (volatile uint32_t i = 0U; i < 20000U; i++)
    {
    }
}

void PS2_Init(void)
{
    PS2_Data_t dummy;

    PS2_GpioInit();
    PS2_DWT_Init();

    PS2_ATT_HIGH();
    PS2_CLK_HIGH();
    PS2_CMD_HIGH();

    PS2_DelayUs(100U);

    (void)PS2_Read(&dummy);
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
    uint8_t i;

    if (data == 0)
    {
        return 0U;
    }

    PS2_ATT_LOW();
    PS2_DelayUs(PS2_BYTE_US);

    for (i = 0U; i < 9U; i++)
    {
        rx[i] = PS2_TransferByte(tx[i]);
        PS2_DelayUs(PS2_BYTE_US);
    }

    PS2_ATT_HIGH();
    PS2_CMD_HIGH();

    for (i = 0U; i < 9U; i++)
    {
        g_ps2_raw[i] = rx[i];
    }

    if ((rx[0] != 0xFFU) ||
        ((rx[1] != 0x41U) && (rx[1] != 0x73U)) ||
        (rx[2] != 0x5AU))
    {
        g_ps2_err_cnt++;
        return 0U;
    }

    g_ps2_ok_cnt++;

    data->mode    = rx[1];
    data->buttons = (uint16_t)(~(((uint16_t)rx[4] << 8) | (uint16_t)rx[3]));

    data->right_x = rx[5];
    data->right_y = rx[6];
    data->left_x  = rx[7];
    data->left_y  = rx[8];

    return 1U;
}
