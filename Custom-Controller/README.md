# Custom-Controller 通信协议说明

本工程是**自定义终端（Custom-Controller）**一侧，通过 `UART8`（`huart8`）向机器人回传 7 个关节角度，走裁判系统串口协议的 **0x0311（自定义终端 → 机器人）** 命令码。协议库见 `../libs/rm-common/protocol/Inc/rm_referee_protocol.h`。

对端 `Heavy/Gimbal` 的 `remote_data.c` 按「0x0311 数据段前 28 字节 = 7 个 float32 小端」解析，顺序与本工程一致。

> 旧的「`0xAA` + seq + 7×int16(×1000) + CRC16」18 字节测试帧已废弃。

## 一、整帧格式（固定 69 字节）

帧结构：`frame_header(5B) | cmd_id(2B) | data(60B) | CRC16(2B)`

| 偏移 | 长度 | 字段 | 值 | 说明 |
| --- | --- | --- | --- | --- |
| 0 | 1 | SOF | `A5` | `RM_SOF` |
| 1–2 | 2 | data_length | `3C 00`（0x003C = 60） | 只统计 data 段，小端 |
| 3 | 1 | seq | `00`→`01`→…→`FF`→`00` | `Arm_Tx_Seq++`，8 位回绕 |
| 4 | 1 | CRC8 | `A6`（seq=0 时） | 覆盖 0–3；反射 CRC8，poly `0x8C`，init `0xFF` |
| 5–6 | 2 | cmd_id | `11 03`（0x0311） | 小端 |
| 7–0x42 | 60 | data | 见第二节 | 0x0311 数据段 |
| 0x43–0x44 | 2 | CRC16 | `FB D3`（= 0xD3FB） | 覆盖 0–66，低字节在前；反射 CRC16，poly `0x8408`，init `0xFFFF` |

CRC8 / CRC16 由 `RM_Frame_Pack()` 内部的 `RM_CRC8_Append()` / `RM_CRC16_Append()` 生成，本工程不再自己实现 CRC。注意协议用的是**反射** CRC（0x8C / 0x8408），与常见 MSB-first 的 CRC-CCITT（0x1021）不通用。

## 二、60 字节数据段

结构体 `Arm_Custom_Data_t`（`APP/Inc/manipulator_comm.h`），自然布局恰好 60 字节，编译期有 `RM_STATIC_ASSERT` 保证。`angle[]` 直接放 IEEE754 float32 小端，**不使用 ×1000 定点缩放**，因此无量化误差、无 `int16` 溢出风险（累计角超过 32.767 rad 不会翻符号），也不需要两端约定缩放系数。

| 帧偏移 | 段内偏移 | 长度 | 字段 | 类型 | 数据来源 / 单位 |
| --- | --- | --- | --- | --- | --- |
| 7–10 | 0–3 | 4 | `angle[0]` yaw | float32 小端 | `Yaw_Motor.total_angle_rad`，rad |
| 11–14 | 4–7 | 4 | `angle[1]` pitch1 | float32 小端 | `Pitch1_Motor.output_total_angle_rad` |
| 15–18 | 8–11 | 4 | `angle[2]` pitch2 | float32 小端 | `Pitch2_Motor.output_total_angle_rad` |
| 19–22 | 12–15 | 4 | `angle[3]` pitch3 | float32 小端 | `Pitch3_Motor.output_total_angle_rad` |
| 23–26 | 16–19 | 4 | `angle[4]` roll1 | float32 小端 | `Roll1_Motor.total_angle_rad` |
| 27–30 | 20–23 | 4 | `angle[5]` roll2 | float32 小端 | `Roll2_Motor.total_angle_rad` |
| 0x1F–0x22 | 24–27 | 4 | `angle[6]` 预留位 | float32 小端 | 固定 `0`（夹爪已改键盘控制，不再经此上传） |
| 0x23–0x42 | 28–59 | 32 | reserved | uint8_t[32] | 全 `0x00`，留扩展 |

接收方向（机器人 → 自定义终端）走 **0x0310**，由 `RM_Parser_Push()` 流式拼帧、校验后存入 `Arm_Pack.data`，其余命令码忽略。

## 三、发送行为

| 项 | 值 |
| --- | --- |
| 调用点 | `Control_Task()` 每 2ms 调 `Arm_Send_Data()` |
| 实际频率 | 内部 `HAL_GetTick()` 限频 20ms → **50Hz**（0x0311 上限 75Hz） |
| 帧长 | 固定 69 字节 |
| 端口 | `UART8` / `huart8`，8N1 |
| 物理发送 | `DMA_USART_Tx_Data(&ARM_HUART, Arm_Tx_Buffer, 69)`，`HAL_UART_TxCpltCallback()` 清忙标志 |
| 忙保护 | 打包前查 `DMA_USART_Tx_Is_Busy()`，忙则跳过本帧，避免改写 DMA 正在搬的缓冲区 |
| 重传 | 无（协议本身无重传） |
| 带宽 | 115200 下约 5.99ms/帧 ≈ 30%；921600 下约 0.75ms/帧 ≈ 3.7% |

## 四、示例帧（seq = 0）

```
0000  A5 3C 00 00 A6 11 03 60 83 10 3D 34 36 7F 3C CA
0010  25 0F 3E 53 7A DD 3D E6 3A 8A 3C DA 0F C9 C0 00
0020  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
0030  00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00
0040  00 00 00 FB D3
```

- `A5 3C 00` → 长度 60；`00` → seq；`A6` → CRC8；`11 03` → 0x0311
- 前 6 个关节角：`0.035282 / 0.015577 / 0.139793 / 0.108143 / 0.016874 / -6.283185`，第 7 个预留位：`0.000000`
- `0x23–0x42` 32 字节全 0 → reserved；末 `FB D3` → CRC16 = `0xD3FB`

## 五、接线 / 抓包前必查

1. **波特率**：本工程 `Core/Src/usart.c` 中 `UART8` 当前为 **115200**；`Gimbal` 侧图传链路 `USART1` 为 **921600**，协议文档规定图传链路 921600 8N1。两端必须一致，改请在 CubeMX `.ioc` 里改后重新生成，避免手改生成文件被覆盖。
2. **软件流控**：cmd_id 低字节是 `0x11`（ASCII DC1 / XON）。抓包用的 USB-TTL 若开启 `Xon/Xoff`，会吞掉 `0x11`（以及 `0x13` XOFF），表现为帧变成 68 字节、后续字段整体左移一位、CRC16 失败。抓包时把流控设为 `None`；串在链路中间的转换器同理。
3. **判断帧完整**：相邻 `A5` 间隔应为 **69 字节**，offset 5–6 应出现 `11 03`。

## 六、相关文件

| 文件 | 作用 |
| --- | --- |
| `APP/Inc/manipulator_comm.h` | 帧长宏、`Arm_Custom_Data_t` / `Arm_Pack_t`、接口声明 |
| `APP/Src/manipulator_comm.c` | 载荷组装、`RM_Frame_Pack`、50Hz 限频、接收解析 |
| `BSP/Src/bsp_usart.c` | DMA 收发、忙标志、接收空闲中断回调 |
| `APP/Src/APP_Tasks.c` | `Control_Task()` 里周期调用 `Arm_Send_Data()` |
| `../libs/rm-common/protocol/Src/rm_referee_protocol.c` | 协议帧打包 / CRC / 流式解析器 |
