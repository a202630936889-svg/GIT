#include "ps2.h"

/* 无线接收器对时序比有线手柄宽容度差，把时钟放慢到 50kHz（周期 20us）。
 * 有线手柄可以跑到 250kHz，但没必要冒这个险。 */
#define PS2_HALF_US     10U
#define PS2_BYTE_US     20U

/* 模拟模式下第二字节返回 0x73，数字模式返回 0x41 */
#define PS2_MODE_ANALOG     0x73U
#define PS2_MODE_ANALOG_P   0x79U
#define PS2_MODE_DIGITAL    0x41U

static uint8_t s_analog = 0U;
static uint8_t s_link   = PS2_LINK_SILENT;

/* 用 DWT 周期计数器做微秒级延时，带超时上限，防止 DWT 没使能时死等 */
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
    /* 时钟和 GPIO 已由 MX_GPIO_Init 配好（PG11/PG13/PG14 输出，PG12 上拉输入），
     * 这里只开 DWT 并让总线进入空闲电平。 */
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
        PS2_DelayUs(PS2_HALF_US);   /* 与 F401 上实测可用的时序保持一致 */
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

/* 强制切进模拟模式：
 *   进配置 -> 设模式字 0x01 并锁定 -> 出配置。
 * 只发一次 0x42 的原装索尼手柄能自己进模拟模式，但大多数克隆接收器
 * 不认，会一直停在数字模式，摇杆读回来就只有 0x00/0x80/0xFF 三档跳变。 */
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

    /* 三字节都要对：0xFF 空闲、第二字节代号、0x5A 开始传输标志 */
    if ((rx[0] != 0xFFU) ||
        ((rx[1] != PS2_MODE_DIGITAL) && (rx[1] != PS2_MODE_ANALOG) &&
         (rx[1] != PS2_MODE_ANALOG_P)) ||
        (rx[2] != 0x5AU))
    {
        /* 区分两种失败：
         *   DAT 一直是高（被 10k 上拉住）-> 接收器根本没在 DAT 上说话
         *   读到了东西但对不上协议       -> 有信号但时序 / 线序不对 */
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

/* 供 main.c 在建立通信后调用一次，把接收器从数字模式切到模拟模式 */
void PS2_SetupAnalogMode(void)
{
    uint8_t i;

    for (i = 0U; i < 3U; i++)
    {
        PS2_ForceAnalog();
        HAL_Delay(5U);
    }
}
