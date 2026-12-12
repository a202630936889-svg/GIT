# serial_f401 —— 串口通信（考核题目 2）

STM32F401CCU6 最小系统板 + USART1，与电脑串口助手通信。
CubeMX 工程名 `test_uart_block`（`.ioc` 与 Keil 工程沿用此名称）。

| 项目 | 内容 |
|---|---|
| MCU | STM32F401CCUx（Cortex-M4，84MHz，256KB Flash / 64KB RAM） |
| 串口 | USART1，`PA9 = TX`、`PA10 = RX` |
| 参数 | **115200 / 8 数据位 / 1 停止位 / 无校验 / 无流控** |
| 板载 LED | `PC13`（推挽输出，初始高电平 = 灭） |
| 固件 | `hex/test_uart_block.hex`（md5 `d5cfe9eb4f0b47def92c556c0ec82790`） |

## 1. 实现的功能

**双向通信**：电脑发字符 `c` → 单片机翻转板载 LED → 单片机回一句 `Pin Toggle Already`。

```c
while (1)
{
  HAL_UART_Receive(&huart1, RxData, 1, 1000);
  if(RxData[0] == 'c')
  {
    HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    char msg[]="Pin Toggle Already\r\n";
    HAL_UART_Transmit (&huart1 ,(uint8_t *)msg ,21,1000);
    RxData[0] = 0;
  }
}
```

要点：

- **接收**：`HAL_UART_Receive()` 阻塞等待，**一次只收 1 字节**，超时 1000ms。
  逐字节判断，不依赖固定帧长——上位机发 `c`、`c1234`、或者串口助手自动追加
  `\r\n`，都不会出现帧错位，只要数据里有 `c` 就会响应；
- **动作**：收到字符 `'c'` 时翻转 `PC13`；
- **回传**：翻转后立刻用 `HAL_UART_Transmit()` 发送 `Pin Toggle Already\r\n`，
  作为调试信息告诉电脑"指令已执行"；
- 处理完把 `RxData[0]` 清零，下一轮超时没收到新数据时不会因为残留的 `'c'` 重复翻转。

## 2. 测试方法

1. 用 USB-TTL 模块接串口：**TXD → PA10(RX)**、**RXD → PA9(TX)**、**GND → GND**
   （注意是交叉接：模块的 TX 接单片机的 RX）；
2. 电脑端打开串口助手，选对应 COM 口，参数设 **115200 / 8N1**，关闭流控；
3. 发送框输入 `c`（或 `c1234` 等以 `c` 开头的内容），点发送：
   - 板载 LED 翻转一次（发一次亮、再发一次灭）；
   - 接收框显示 `Pin Toggle Already`；
4. 发送不含 `c` 的内容（例如 `a1234`），LED 不动，也不会有回复。

## 3. 引脚分配

| 功能 | 引脚 | 模式 |
|---|---|---|
| USART1_TX | PA9 | 复用推挽（AF7） |
| USART1_RX | PA10 | 复用推挽（AF7） |
| LED | PC13 | 推挽输出，初始高电平 |

## 4. 时钟配置

板载 **25MHz** 晶振（WeAct F401CCU6 的标配）：HSE 25MHz → PLL（M=12, N=96, P=4）
→ **SYSCLK = 50MHz**，AHB = 50MHz，APB1 = 25MHz，APB2 = 50MHz，
`FLASH_LATENCY_1`，电压调节 `PWR_REGULATOR_VOLTAGE_SCALE2`。

> 注意这个工程的主频是 50MHz，和 `car_f427/`（180MHz）不同，两者的
> `SystemClock_Config()` 不能互抄——波特率寄存器由 HAL 按 `HAL_RCC_GetPCLK2Freq()`
> 自动计算，主频改了但时钟树配错会导致实际波特率偏差、串口乱码。
>
> USART1 挂在 APB2（50MHz），115200 波特率下 `BRR ≈ 434`，
> 实际约 115207，误差 +0.006%，在容限内。

## 5. 编译与烧录

```bash
# Keil 命令行（-b 全量重建）
"C:/Users/36877/AppData/Local/Keil_v5/UV4/UV4.exe" -b test_uart_block.uvprojx -j0 -o build.log
```

当前构建结果：**0 Error / 0 Warning**，
`Code = 5614 B，RO-data = 462 B，RW-data = 16 B，ZI-data = 1720 B`
（Flash 约 5.9KB / 256KB，RAM 约 1.7KB / 64KB）。

烧录方式：ST-Link 接 SWD，或用 STM32CubeProgrammer 下载 `hex/test_uart_block.hex`。

## 6. 说明

题目要求"实现单片机与电脑的通信，并输出调试信息"，本工程两个方向都已实现：

| 方向 | 函数 | 内容 |
|---|---|---|
| 电脑 → 单片机 | `HAL_UART_Receive()` | 字符 `c` 作为翻转指令 |
| 单片机 → 电脑 | `HAL_UART_Transmit()` | `Pin Toggle Already` 作为执行回执 |

收发都用 HAL 的轮询（阻塞）接口，不占中断、不建 DMA。

提交前源码已按统一规则去注释：`Core/` 下仅清理
`/* USER CODE BEGIN */ .. /* USER CODE END */` 区内的自写注释，
其余为 CubeMX 生成的框架代码。去注释后重新编译 `0 Error / 0 Warning`，
hex 与去注释前字节完全一致（md5 `d5cfe9eb4f0b47def92c556c0ec82790`）。
