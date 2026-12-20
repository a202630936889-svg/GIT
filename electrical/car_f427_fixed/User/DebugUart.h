#ifndef __DEBUG_UART_H
#define __DEBUG_UART_H

#include "main.h"

/* 调试串口固定使用主控板 J_UART1（XH-4P: 1=GND, 2=+3V3_DIG, 3=TX/PA9, 4=RX/PA10）
 * 波特率 115200 8N1，非阻塞中断收发，不卡 10ms 控制主循环。 */
#define DEBUG_UART_BAUD      115200U

typedef enum
{
    DEBUG_CMD_NONE = 0,
    DEBUG_CMD_STATUS,
    DEBUG_CMD_TOGGLE_LED
} DebugUart_Cmd_t;

extern UART_HandleTypeDef huart1;

void            DebugUart_Init(void);
void            DebugUart_Write(const char *data, uint16_t len);
void            DebugUart_Printf(const char *fmt, ...);
uint8_t         DebugUart_IsStreamOn(void);
DebugUart_Cmd_t DebugUart_PollCmd(void);

#endif
