#include "DebugUart.h"
#include <stdarg.h>
#include <string.h>

#define DEBUG_TX_RING_SIZE   256U
#define DEBUG_RX_LINE_SIZE   32U
#define DEBUG_RX_IDLE_MS     30U

UART_HandleTypeDef huart1;

static uint8_t           s_tx_ring[DEBUG_TX_RING_SIZE];
static volatile uint16_t s_tx_head  = 0U;
static volatile uint16_t s_tx_tail  = 0U;
static volatile uint16_t s_tx_chunk = 0U;
static volatile uint8_t  s_tx_busy  = 0U;

static uint8_t           s_rx_byte  = 0U;
static char              s_rx_line[DEBUG_RX_LINE_SIZE];
static volatile uint8_t  s_rx_len       = 0U;
static volatile uint8_t  s_rx_ready     = 0U;
static volatile uint32_t s_rx_last_tick = 0U;

static uint8_t           s_stream_on = 1U;

static void DebugUart_KickTx(void)
{
    uint16_t head;
    uint16_t tail;
    uint16_t chunk;

    if (s_tx_busy != 0U)
    {
        return;
    }

    head = s_tx_head;
    tail = s_tx_tail;
    if (head == tail)
    {
        return;
    }

    if (head > tail)
    {
        chunk = (uint16_t)(head - tail);
    }
    else
    {
        chunk = (uint16_t)(DEBUG_TX_RING_SIZE - tail);
    }

    s_tx_chunk = chunk;
    s_tx_busy  = 1U;
    if (HAL_UART_Transmit_IT(&huart1, &s_tx_ring[tail], chunk) != HAL_OK)
    {
        s_tx_chunk = 0U;
        s_tx_busy  = 0U;
    }
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance == USART1)
    {
        __HAL_RCC_USART1_CLK_ENABLE();
        __HAL_RCC_GPIOA_CLK_ENABLE();

        /* PA9 = USART1_TX, PA10 = USART1_RX -> J_UART1 */
        gpio.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
        gpio.Mode      = GPIO_MODE_AF_PP;
        gpio.Pull      = GPIO_PULLUP;
        gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
        gpio.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOA, &gpio);

        HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
        HAL_NVIC_EnableIRQ(USART1_IRQn);
    }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        __HAL_RCC_USART1_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9 | GPIO_PIN_10);
        HAL_NVIC_DisableIRQ(USART1_IRQn);
    }
}

void DebugUart_Init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = DEBUG_UART_BAUD;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;

    if (HAL_UART_Init(&huart1) != HAL_OK)
    {
        Error_Handler();
    }

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
}

void DebugUart_Write(const char *data, uint16_t len)
{
    uint16_t i;

    if ((data == NULL) || (len == 0U))
    {
        return;
    }

    HAL_NVIC_DisableIRQ(USART1_IRQn);

    for (i = 0U; i < len; i++)
    {
        uint16_t next = (uint16_t)((s_tx_head + 1U) % DEBUG_TX_RING_SIZE);
        if (next == s_tx_tail)
        {
            break;   /* 环形缓冲满则丢弃新字节，绝不阻塞控制循环 */
        }
        s_tx_ring[s_tx_head] = (uint8_t)data[i];
        s_tx_head = next;
    }

    DebugUart_KickTx();

    HAL_NVIC_EnableIRQ(USART1_IRQn);
}

static uint16_t DebugUart_AppendChar(char *buf, uint16_t pos, uint16_t cap, char ch)
{
    if (pos < cap)
    {
        buf[pos++] = ch;
    }
    return pos;
}

static uint16_t DebugUart_AppendUint(char *buf, uint16_t pos, uint16_t cap, uint32_t val)
{
    char tmp[10];
    uint8_t n = 0U;

    if (val == 0U)
    {
        return DebugUart_AppendChar(buf, pos, cap, '0');
    }

    while (val > 0U)
    {
        tmp[n++] = (char)('0' + (val % 10U));
        val /= 10U;
    }

    while (n > 0U)
    {
        n--;
        pos = DebugUart_AppendChar(buf, pos, cap, tmp[n]);
    }
    return pos;
}

void DebugUart_Printf(const char *fmt, ...)
{
    char buf[128];
    const uint16_t cap = (uint16_t)(sizeof(buf) - 1U);
    uint16_t pos = 0U;
    va_list args;

    if (fmt == NULL)
    {
        return;
    }

    va_start(args, fmt);

    while ((*fmt != '\0') && (pos < cap))
    {
        if (*fmt != '%')
        {
            pos = DebugUart_AppendChar(buf, pos, cap, *fmt);
            fmt++;
            continue;
        }

        fmt++;
        if (*fmt == '\0')
        {
            break;
        }

        if (*fmt == 's')
        {
            const char *s = va_arg(args, const char *);
            if (s == NULL)
            {
                s = "(null)";
            }
            while ((*s != '\0') && (pos < cap))
            {
                pos = DebugUart_AppendChar(buf, pos, cap, *s);
                s++;
            }
        }
        else if (*fmt == 'd')
        {
            int v = va_arg(args, int);
            uint32_t mag;
            if (v < 0)
            {
                pos = DebugUart_AppendChar(buf, pos, cap, '-');
                mag = (uint32_t)(0U - (uint32_t)v);
            }
            else
            {
                mag = (uint32_t)v;
            }
            pos = DebugUart_AppendUint(buf, pos, cap, mag);
        }
        else if (*fmt == 'u')
        {
            unsigned int v = va_arg(args, unsigned int);
            pos = DebugUart_AppendUint(buf, pos, cap, (uint32_t)v);
        }
        else
        {
            pos = DebugUart_AppendChar(buf, pos, cap, *fmt);
        }
        fmt++;
    }

    va_end(args);

    DebugUart_Write(buf, pos);
}

uint8_t DebugUart_IsStreamOn(void)
{
    return s_stream_on;
}

DebugUart_Cmd_t DebugUart_PollCmd(void)
{
    char cmd[DEBUG_RX_LINE_SIZE];
    uint8_t has_cmd = 0U;

    HAL_NVIC_DisableIRQ(USART1_IRQn);

    if ((s_rx_ready == 0U) && (s_rx_len > 0U) &&
        ((HAL_GetTick() - s_rx_last_tick) >= DEBUG_RX_IDLE_MS))
    {
        s_rx_line[s_rx_len] = '\0';
        s_rx_ready = 1U;
    }

    if (s_rx_ready != 0U)
    {
        memcpy(cmd, s_rx_line, (size_t)s_rx_len + 1U);
        s_rx_len   = 0U;
        s_rx_ready = 0U;
        has_cmd    = 1U;
    }

    HAL_NVIC_EnableIRQ(USART1_IRQn);

    if (has_cmd == 0U)
    {
        return DEBUG_CMD_NONE;
    }

    if ((strcmp(cmd, "p") == 0) || (strcmp(cmd, "P") == 0))
    {
        s_stream_on = (uint8_t)(s_stream_on ^ 1U);
        DebugUart_Printf("[DBG] stream=%s\r\n", (s_stream_on != 0U) ? "ON" : "OFF");
        return DEBUG_CMD_NONE;
    }

    if ((strcmp(cmd, "t") == 0) || (strcmp(cmd, "T") == 0) ||
        (strcmp(cmd, "c1234") == 0))
    {
        return DEBUG_CMD_TOGGLE_LED;
    }

    if ((strcmp(cmd, "s") == 0) || (strcmp(cmd, "S") == 0))
    {
        return DEBUG_CMD_STATUS;
    }

    if ((strcmp(cmd, "h") == 0) || (strcmp(cmd, "H") == 0) ||
        (strcmp(cmd, "?") == 0))
    {
        DebugUart_Printf("cmds: h=help s=status p=stream t/c1234=toggle_led\r\n");
        return DEBUG_CMD_NONE;
    }

    DebugUart_Printf("[DBG] rx=\"%s\" (send h for help)\r\n", cmd);
    return DEBUG_CMD_NONE;
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
    {
        return;
    }

    s_tx_tail  = (uint16_t)((s_tx_tail + s_tx_chunk) % DEBUG_TX_RING_SIZE);
    s_tx_chunk = 0U;
    s_tx_busy  = 0U;
    DebugUart_KickTx();
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    uint8_t b;

    if (huart->Instance != USART1)
    {
        return;
    }

    b = s_rx_byte;
    if (s_rx_ready == 0U)
    {
        if ((b == (uint8_t)'\r') || (b == (uint8_t)'\n'))
        {
            if (s_rx_len > 0U)
            {
                s_rx_line[s_rx_len] = '\0';
                s_rx_ready = 1U;
            }
        }
        else if (s_rx_len < (DEBUG_RX_LINE_SIZE - 1U))
        {
            s_rx_line[s_rx_len] = (char)b;
            s_rx_len++;
            s_rx_last_tick = HAL_GetTick();
        }
    }

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1)
    {
        return;
    }

    (void)HAL_UART_Receive_IT(&huart1, &s_rx_byte, 1U);
}
