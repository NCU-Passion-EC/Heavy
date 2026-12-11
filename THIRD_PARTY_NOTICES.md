# 第三方声明（THIRD_PARTY NOTICES）

本仓库 `Heavy` 的自有代码以 MIT 许可发布（见 `LICENSE`）。以下第三方组件与协议规范随本仓分发或在本仓编译中被引用，其许可条款汇总如下。各组件自带的许可证文件均保留在原目录（如 `Drivers/*/LICENSE.txt`、`Middlewares/Third_Party/FreeRTOS/Source/LICENSE`）。

## 表 1 · 随仓分发的第三方组件

| 组件 | 许可 | 位置 | 备注 |
| --- | --- | --- | --- |
| STM32F4xx_HAL_Driver | BSD-3-Clause | `{Chassis,Gimbal,Custom-Controller}/Drivers/STM32F4xx_HAL_Driver/` | ST 官方 HAL 库 |
| STM32H7xx_HAL_Driver | BSD-3-Clause | `Manipulator/Drivers/STM32H7xx_HAL_Driver/` | ST 官方 HAL 库 |
| CMSIS | Apache License 2.0 | 四板 `*/Drivers/CMSIS/` | 器件定义与核头文件 |
| FreeRTOS Kernel | MIT | 四板 `*/Middlewares/Third_Party/FreeRTOS/` | 实时内核，CMSIS-RTOS V2 封装 |
| STM32 USB Device Library | SLA0044（ST 软件许可协议） | `Gimbal/Middlewares/ST/STM32_USB_Device_Library/` | 云台板 USB 设备栈 |

## 表 2 · 协议规范（实现为自研代码）

| 规范 | 来源 | 位置 |
| --- | --- | --- |
| 达妙（DAMIAO）电机协议 | 达妙官方文档 | 经子仓 `libs/rm-common`（`protocol/`，DM4310/DM4340/DM8009 等） |
| RoboMaster 裁判系统协议 | 大疆 RoboMaster 官方文档 | 经子仓 `libs/rm-common`（`protocol/Inc/remote_data.h`） |
| 大疆电机协议（M3508/M2006/GM6020） | 大疆 RoboMaster 官方文档 | 经子仓 `libs/rm-common`（`protocol/`） |

## 说明

1. 表 2 的"协议规范"条目表示代码实现所依据的外部协议文档，本仓不包含其原始文档副本；对应帧格式、字段编码、换算系数（如 M3508=20A/16384）属于协议接口事实，按其实现为自研代码。更多细节见子仓 `libs/rm-common/THIRD_PARTY_NOTICES.md`。
2. 各第三方组件的许可全文以其随附许可证文件为准；本表仅为快速索引，不替代原始许可证。
