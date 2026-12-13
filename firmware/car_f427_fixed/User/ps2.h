#ifndef __PS2_H
#define __PS2_H

#include "main.h"

/* 主控板 J_PS2（1x6P）直插无线接收器，MCU 侧引脚：
 *   PG11 = ATT(CS)   PG12 = DAT   PG13 = CLK   PG14 = CMD  */
#define PS2_ATT_LOW()    HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_RESET)
#define PS2_ATT_HIGH()   HAL_GPIO_WritePin(PS2_ATT_GPIO_Port, PS2_ATT_Pin, GPIO_PIN_SET)
#define PS2_CLK_LOW()    HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_RESET)
#define PS2_CLK_HIGH()   HAL_GPIO_WritePin(PS2_CLK_GPIO_Port, PS2_CLK_Pin, GPIO_PIN_SET)
#define PS2_CMD_LOW()    HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_RESET)
#define PS2_CMD_HIGH()   HAL_GPIO_WritePin(PS2_CMD_GPIO_Port, PS2_CMD_Pin, GPIO_PIN_SET)
#define PS2_DAT_READ()   HAL_GPIO_ReadPin(PS2_DAT_GPIO_Port, PS2_DAT_Pin)

#define PS2_BTN_SELECT    (1U << 0)
#define PS2_BTN_L3        (1U << 1)
#define PS2_BTN_R3        (1U << 2)
#define PS2_BTN_START     (1U << 3)
#define PS2_BTN_UP        (1U << 4)
#define PS2_BTN_RIGHT     (1U << 5)
#define PS2_BTN_DOWN      (1U << 6)
#define PS2_BTN_LEFT      (1U << 7)
#define PS2_BTN_L2        (1U << 8)
#define PS2_BTN_R2        (1U << 9)
#define PS2_BTN_L1        (1U << 10)
#define PS2_BTN_R1        (1U << 11)
#define PS2_BTN_TRIANGLE  (1U << 12)
#define PS2_BTN_CIRCLE    (1U << 13)
#define PS2_BTN_CROSS     (1U << 14)
#define PS2_BTN_SQUARE    (1U << 15)

/* 摇杆原始值：0x00 在左/上，0x80 居中，0xFF 在右/下 */
#define PS2_AXIS_CENTER   0x80U

typedef struct
{
    uint8_t  mode;
    uint16_t buttons;
    uint8_t  right_x;
    uint8_t  right_y;
    uint8_t  left_x;
    uint8_t  left_y;
} PS2_Data_t;

/* 最近一帧的链路状态 */
#define PS2_LINK_OK        0U   /* 协议头正确 */
#define PS2_LINK_SILENT    1U   /* DAT 恒为高：接收器没在 DAT 上应答 */
#define PS2_LINK_GARBAGE   2U   /* 有数据但不是合法帧 */

void    PS2_Init(void);
uint8_t PS2_Read(PS2_Data_t *data);
uint8_t PS2_IsAnalog(void);
uint8_t PS2_GetLink(void);

/* 建立通信后调用一次，把接收器由数字模式切到模拟模式（摇杆才有连续值） */
void    PS2_SetupAnalogMode(void);

#endif
