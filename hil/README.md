# HIL 测试框架（路线 A：真板 + 上位机）

在真实 STM32 板子上做"硬件在环"测试的最小框架。当前已完成**首条闭环**：
上位机注入遥控帧 → 云台真板解析 → 板子在 CAN2 广播 0x110 → 上位机监听并断言。

## 目录结构

```
hil/
├── transport/    I/O 通道抽象（串口 / USB-CAN），板子无关
├── protocol/     协议组帧/校验（CRC16、遥控帧、CAN 常量、0x110 解析）
├── inject/       注入器：向板子发激励（遥控帧）
├── monitor/      监听 + 断言（CAN 监听器、断言库）
├── cases/        测试用例
└── tests_offline.py   离线自测（不碰硬件，验证纯软件层）
```

## 环境准备

```sh
pip install pyserial python-can
```

Linux 上若用 USB-CAN（socketcan），需要先让内核识别：
```sh
# 以 MCP2515 / USB-CAN 为例，具体命令取决于你的适配器
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0
```

## 跑离线自测（先确认框架本身正确）

```sh
cd hil
python3 tests_offline.py
```

## 跑首条闭环（需要真板接线）

接线要求：
- **串口**：上位机 USB 转串口 TX/RX → 云台 **VT13 图传串口**（huart6，115200 8N1），
  用于注入遥控帧。
- **CAN**：USB-CAN 适配器 → 云台 **CAN2**（板间通信总线，1Mbps），用于监听 0x110 广播。

```sh
cd hil
python3 -m hil.cases.remote_to_can /dev/ttyUSB0 can0 socketcan
#                                └─串口设备   └CAN口 └CAN接口类型
```

预期输出：收到 0x110 帧，`mode_selection=2`（取头模式），断言通过。

## 关键前提

首条闭环断言的是 **0x110 广播**。当前云台固件里 `Gimbal_Remote_Data_Send()`
在 `Gimbal/APP/Src/motor_control.c` 中被注释停发（调车期间临时停用）。
**跑这个用例前，需要先恢复该函数调用**，否则监听不到 0x110。

## 协议参考（与固件一致）

- 遥控帧：`0xA9 0x53` + 17 字节载荷 + CRC16(2B，低字节在前)，21 字节。
- CRC16：MCRF4XX（poly 0x1021 反射，init 0xFFFF），check 值 0x6F91。
- 0x110 帧：`[6]` 低 4 位 mode_selection、高 4 位 switch_toggle，`[7]` 链路在线位图。
- mode_selection 取值：LEFT=0 / RIGHT=1 / PAUSE=2 / TRIGGER=4。

## 后续规划

- 第 2 步：协议抽成配置驱动（`hil_config.yaml`），"换工程 = 换一份配置"。
- 第 3 步：本地 Web GUI（浏览器点按钮测、看结果）。
- 路线 B：加第二块 MCU 当"假电机"，测电机闭环与时序。
