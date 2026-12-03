#include "PS2.h"

#define PS2_DAT_GPIO_Port GPIOB
#define PS2_DAT_Pin       GPIO_PIN_15

#define PS2_CMD_GPIO_Port GPIOB
#define PS2_CMD_Pin       GPIO_PIN_14

#define PS2_ATT_GPIO_Port GPIOB
#define PS2_ATT_Pin       GPIO_PIN_12

#define PS2_CLK_GPIO_Port GPIOB
#define PS2_CLK_Pin       GPIO_PIN_13

#define PS2_CLK_HIGH() HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_SET)
#define PS2_CLK_LOW()  HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_RESET)

#define PS2_CMD_HIGH() HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_SET)
#define PS2_CMD_LOW()  HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_RESET)

#define PS2_ATT_HIGH() HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_SET)
#define PS2_ATT_LOW()  HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_RESET)

#define PS2_DAT_READ() HAL_GPIO_ReadPin(PS2_DAT_GPIO_Port, PS2_DAT_Pin)

static void PS2_DelayUs(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;

    uint32_t ticks =
        us * (HAL_RCC_GetHCLKFreq() / 1000000U);

    while ((DWT->CYCCNT - start) < ticks);
}

static void PS2_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0;

    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static uint8_t PS2_TransferByte(uint8_t send_data)
{
    uint8_t receive_data = 0;

    for (uint8_t i = 0; i < 8; i++)
    {
        PS2_CLK_HIGH();

        if (send_data & (1U << i))
            PS2_CMD_HIGH();
        else
            PS2_CMD_LOW();

        PS2_DelayUs(2);

        PS2_CLK_LOW();

        if (PS2_DAT_READ() == GPIO_PIN_SET)
            receive_data |= (1U << i);

        PS2_DelayUs(2);
    }

    return receive_data;
}

void PS2_Init(void)
{
    PS2_DWT_Init();

    PS2_ATT_HIGH();
    PS2_CLK_HIGH();
    PS2_CMD_HIGH();

    PS2_DelayUs(10);
}

uint8_t PS2_Read(PS2_Data_t *data)
{
    uint8_t tx[9] =
    {
        0x01, 0x42, 0x00,
        0x00, 0x00, 0x00,
        0x00, 0x00, 0x00
    };

    uint8_t rx[9] = {0};

    PS2_ATT_LOW();

    PS2_DelayUs(10);

    for (uint8_t i = 0; i < 9; i++)
    {
        rx[i] = PS2_TransferByte(tx[i]);
    }

    PS2_ATT_HIGH();

    data->mode = rx[1];

    data->button1 = rx[3];
    data->button2 = rx[4];

    data->right_x = rx[5];
    data->right_y = rx[6];

    data->left_x = rx[7];
    data->left_y = rx[8];

    /*
     * 常见模拟模式返回值为0x73。
     * 0x41通常表示数字模式。
     */

    if (data->mode == 0x73)
        return 1;

    return 0;
}