# 智能车硬件设计

[下载九页原理图 PNG 压缩包](schematics.zip) · [返回整车项目](../README.md)

原理图包含集成板与分板设计。下表按图纸索引列出器件，便于对照不同版本的信号路径。

| 图纸 | 电路与器件 |
| --- | --- |
| Core | Infineon SAK-TC264D-40F200N BC 主控核心电路 |
| MDI | TC264DA 主控、两颗 DRV8701ERGER、八颗 TPH1R403NL 功率 MOSFET、SCT2450STER 降压电路及 CH340G USB 转串口 |
| M1、M2 | 主控板方案，含 TC264DA、SCT2450STER 与 RT9013 供电电路 |
| D1、D2 | 双路电机驱动，含 SN74HC125PWR 缓冲器、DRV8701 栅极驱动与外置 MOSFET 全桥 |
| HCI | 七个按键、蜂鸣器及 FPC 接口 |
| G、U | 陀螺仪接口与 USB 转接板 |

## PCB 布线预览

点击任意截图可查看原图。公开资料仅包含截图和原理图导出文件。

| 电机驱动板 | 主控板 |
| --- | --- |
| [![驱动板 1](pcb/board-1.png)](pcb/board-1.png) | [![主控板 3](pcb/board-3.png)](pcb/board-3.png) |
| [![驱动板 2](pcb/board-2.png)](pcb/board-2.png) | [![主控板 4](pcb/board-4.png)](pcb/board-4.png) |
