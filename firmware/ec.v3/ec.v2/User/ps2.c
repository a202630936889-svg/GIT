#include "ps2.h"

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

/*
 * 半个时钟周期的长度(us)。
 * 原来 2us -> 250kHz 偏快, 先用 4us(~125kHz)保守一些。
 * 如果读取仍然不稳定, 可以加大到 10us, 并用逻辑分析仪确认 9 字节波形。
 */
#define PS2_HALF_US 4U

static uint32_t ps2_ticks_per_us = 0U;

static void PS2_DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;

    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

    ps2_ticks_per_us = HAL_RCC_GetHCLKFreq() / 1000000U;

    if (ps2_ticks_per_us == 0U)
    {
        ps2_ticks_per_us = 1U;
    }
}

/*
 * 微秒延时。
 * 1) 正常用 DWT 周期计数器, 精度远好于 HAL_Delay;
 * 2) 万一 DWT 没被打开(例如 PS2_Init 没被调用、或者被调试器复位过),
 *    退化成空循环, 绝对不允许死等 —— 原来的写法在这种情况下会让整个
 *    程序卡死在这里。
 */
static void PS2_DelayUs(uint32_t us)
{
    if ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) == 0U)
    {
        while (us-- > 0U)
        {
            for (volatile uint32_t i = 0U; i < 40U; i++)
            {
                __NOP();
            }
        }

        return;
    }

    uint32_t start  = DWT->CYCCNT;
    uint32_t target = us * ps2_ticks_per_us;

    while ((DWT->CYCCNT - start) < target)
    {
    }
}

/*
 * PS2 是类 SPI 的同步串行口:
 *   - 空闲时 CLK / ATT / CMD 都是高电平;
 *   - 主机在 CLK 高电平期间改变 CMD;
 *   - 控制器在时钟下降沿更新 DAT, 主机在 CLK 低电平期间采样。
 * 所以正确顺序是: 先摆好命令位 -> 拉低时钟 -> 等从机把数据放稳 -> 采样
 * -> 再拉高时钟。原来"拉低时钟后立刻读 DAT"正好读在从机换数据的时刻上。
 */
static uint8_t PS2_TransferByte(uint8_t send_data)
{
    uint8_t receive_data = 0U;

    for (uint8_t i = 0U; i < 8U; i++)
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

void PS2_Init(void)
{
    PS2_DWT_Init();

    PS2_ATT_HIGH();
    PS2_CLK_HIGH();
    PS2_CMD_HIGH();

    PS2_DelayUs(100U);

    /* 上电后第一帧通常无效, 先读一次把链路"打开" */
    {
        PS2_Data_t dummy;

        (void)PS2_Read(&dummy);
    }
}

uint8_t PS2_Read(PS2_Data_t *data)
{
    uint8_t tx[9] =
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

    PS2_ATT_LOW();

    PS2_DelayUs(10U);

    for (uint8_t i = 0U; i < 9U; i++)
    {
        rx[i] = PS2_TransferByte(tx[i]);
    }

    PS2_ATT_HIGH();

    PS2_DelayUs(10U);

    data->mode = rx[1];

    data->button1 = rx[3];
    data->button2 = rx[4];

    data->right_x = rx[5];
    data->right_y = rx[6];

    data->left_x = rx[7];
    data->left_y = rx[8];

    /*
     * 应答帧格式(9 字节):
     *   rx[0] = 0xFF (起始)
     *   rx[1] = 0x41(数字模式) / 0x73 或 0x79(模拟模式)  <- 模式
     *   rx[2] = 0x5A (应答)
     *   rx[3] = 按键1, rx[4] = 按键2
     *   rx[5..8] = 右摇杆 X/Y, 左摇杆 X/Y
     *
     * 原来只认 0x73: 手柄的 ANALOG 灯没亮(数字模式 0x41)时会被判成
     * "没连上", 于是 START 永远解不了锁。数字模式下按键同样可用。
     */
    if ((data->mode == 0x41U) ||
        (data->mode == 0x73U) ||
        (data->mode == 0x79U))
    {
        return 1U;
    }

    return 0U;
}
