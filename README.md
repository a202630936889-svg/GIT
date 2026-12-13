# 2027 机甲杯 · 电控与视觉

[电控考核说明](firmware/) · [算法中期材料](ROBOMINI2027_算法中期/) · [演示视频与截图](ROBOMINI2027_算法中期/分项演示/)

## F427 初级小车

日常开发从 **[修复版](firmware/car_f427_fixed/)** 开始。两个版本的 Keil 工程都叫 `car_f427.uvprojx`，打开前请核对上级目录。

| 版本 | 主要内容 | 技术文档 |
| --- | --- | --- |
| [car_f427_fixed](firmware/car_f427_fixed/) | 控制逻辑修复、USART1 调试串口、GCC 构建脚本 | [中期考核文档](firmware/car_f427_fixed/docs/技术文档_2027机甲杯电控中期考核.md) |
| [car_f427](firmware/car_f427/) | 原版四驱麦轮、PS2 手柄和舵机控制，供版本对照 | [原版说明](firmware/car_f427/技术文档.md) |

## 单项电控工程

| 项目 | 用途 | Keil 工程 |
| --- | --- | --- |
| [F401 减速电机](firmware/jgb37_545_f401/) | JGB37-545 电机测试与 PS2 遥控 | [jgb37_545_f401.uvprojx](firmware/jgb37_545_f401/MDK-ARM/jgb37_545_f401.uvprojx) |
| [F401 舵机](firmware/servo_f401/) | PS2 遥控与往返扫掠测试 | [servo_f401.uvprojx](firmware/servo_f401/MDK-ARM/servo_f401.uvprojx) |
| [F401 串口](firmware/serial_f401/) | 串口通信考核 | [test_uart_block.uvprojx](firmware/serial_f401/MDK-ARM/test_uart_block.uvprojx) |
| [ec.v3](firmware/ec.v3/) | 魏通编写，沿用原工程名 ec.v2 | [ec.v2.uvprojx](firmware/ec.v3/ec.v2/MDK-ARM/ec.v2.uvprojx) |

## ROBOMINI 2027 算法中期

由队友黄森荣编写。[技术说明 PDF](ROBOMINI2027_算法中期/00_算法中期考核技术说明.pdf) 汇总了考核内容，评审时可对照[分项演示](ROBOMINI2027_算法中期/分项演示/)和[核对记录](ROBOMINI2027_算法中期/核对记录/)。

## 目录变更

原根目录的六个电控工程统一移到 `firmware/<原目录名>/`。如使用本地快捷方式或构建脚本，请更新工程根路径。算法材料路径保持不变。[历史练习文件](archive/)单独存放。
