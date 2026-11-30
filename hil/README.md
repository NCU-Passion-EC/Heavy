# HIL 测试框架（路线 A：真板 + 上位机）

在真实 STM32 板子上做"硬件在环"测试的最小框架。当前已完成：
- **首条闭环**：上位机注入遥控帧 → 云台真板解析 → CAN2 广播 0x110 → 监听断言。
- **配置驱动**：协议细节（帧头/CRC/字段布局/CAN ID）进 `hil_config.json`，换工程=换配置。
- **本地 Web GUI**：浏览器点按钮测、实时看 CAN 抓帧。

## 目录结构

```
hil/
├── hil_config.json   协议配置（换工程改这里）
├── transport/    I/O 通道抽象（串口 / USB-CAN），板子无关
├── protocol/     CRC16、遥控帧组帧、CAN 解析、配置加载、codec
├── inject/       注入器：向板子发激励（遥控帧）
├── monitor/      监听 + 断言（CAN 监听器、断言库）
├── cases/        测试用例
├── webui.py      本地 Web GUI
└── tests_offline.py   离线自测（不碰硬件，验证纯软件层）
```

## 环境准备

```sh
pip install pyserial python-can
```

Linux 上若用 USB-CAN（socketcan）：
```sh
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0
```

## 跑离线自测（先确认框架本身正确）

```sh
cd hil
python3 tests_offline.py
```

## 跑首条闭环（命令行，需要真板接线）

```sh
# 在 Code/Heavy 目录下
python3 -m hil.cases.remote_to_can /dev/ttyUSB0 can0 socketcan
```

## 启动 Web GUI（浏览器点按钮测）

```sh
# 在 Code/Heavy 目录下
python3 -m hil.webui --port 8000
# 浏览器打开 http://127.0.0.1:8000
```

页面可：配置串口/CAN → 连接 → 点按钮注入遥控帧（切模式）→ 实时看 CAN 抓帧。

## 换工程（通用化）

1. 复制 `hil_config.json`，改帧头、CRC、字段布局、CAN ID。
2. 若有特殊位压缩字段，在 `protocol/codecs.py` 里加一个 codec 并在配置里标注。
3. 其余框架代码不用动。

## 关键前提

首条闭环断言 **0x110 广播**。云台固件 `Gimbal_Remote_Data_Send()` 需处于启用状态
（已恢复，见提交 70f111c）。

## 协议参考（与固件一致）

- 遥控帧：`0xA9 0x53` + 17 字节载荷 + CRC16(2B，低字节在前)，21 字节。
- CRC16：MCRF4XX（poly 0x1021 反射，init 0xFFFF），check 值 0x6F91。
- 0x110 帧：`[6]` 低 4 位 mode_selection、高 4 位 switch_toggle，`[7]` 链路在线位图。
- mode_selection 取值：LEFT=0 / RIGHT=1 / PAUSE=2 / TRIGGER=4。

## 后续规划

- 路线 B：加第二块 MCU 当"假电机"，测电机闭环与时序。
- 路线 C：树莓派自托管 runner，接入 GitHub Actions，实现"push 自动 HIL"。
