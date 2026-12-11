# HIL 测试框架 + 调试平台（真板在环 + 假电机）

在真实 STM32 板子上做"硬件在环"测试 + 通用嵌入式调试上位的框架。当前包含：
- **首条闭环**：上位机注入遥控帧 → 云台真板解析 → CAN2 广播 0x110 → 监听断言。
- **配置驱动**：协议细节（帧头/CRC/字段布局/CAN ID）进 `hil_config.json`，换工程=换配置。
- **假电机（路线 B）**：`fake_motor/` 纯 Python 电机模型，被测板不接真电机也能闭环。
- **本地 Web GUI**：浏览器点按钮测、实时看 CAN 抓帧。
- **调试平台**：接入主控后看外设实时数据 + Canvas 波形（IMU 姿态、CAN 帧字段）。

## 目录结构

```
hil/
├── hil_config.json   协议配置（换工程改这里）
├── transport/    I/O 通道抽象（串口 / USB-CAN），板子无关
├── protocol/     CRC16、遥控帧组帧、CAN 解析、配置加载、codec
├── inject/       注入器：向板子发激励（遥控帧）
├── monitor/      监听 + 断言（CAN 监听器、断言库）
├── cases/        测试用例
├── fake_motor/   假电机（路线 B：Python 电机模型，见其 README）
├── debug_platform/  调试平台（数据采集 + 波形显示）
├── webui.py      测试 GUI（点按钮注入 + 看 CAN）
├── setup_runner.sh  Zero 3W 环境一键部署脚本（路线 C）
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
# 或统一入口
python3 -m hil --offline-only
```

## 跑首条闭环（命令行，需要真板接线）

```sh
# 在 Code/Heavy 目录下
python3 -m hil.cases.remote_to_can /dev/ttyUSB0 can0 socketcan
# 或统一入口（串行跑所有硬件用例）
python3 -m hil --uart /dev/ttyUSB0 --can can0
```

## 启动 Web GUI（浏览器点按钮测）

```sh
# 在 Code/Heavy 目录下
python3 -m hil.webui --port 8000
# 浏览器打开 http://127.0.0.1:8000
```

## 调试工作台

```sh
# 接真板：串口读 MiniPC 帧（IMU 姿态）+ CAN 监听
python3 -m hil.debug_platform.server --uart /dev/ttyUSB0 --can can0

# 无真板先看效果（模拟数据源）
python3 -m hil.debug_platform.demo --port 8000
# 浏览器打开 http://127.0.0.1:8000
```

- 在信号通道里搜索、勾选要绘制的信号。所有曲线共用同一条时间轴，时间窗可设为 1、5、10、30 或 60 秒。相同单位的通道共用量程，混合单位时按各组量程绘制，测量游标会显示原始数值。
- 点击「暂停」冻结波形、数值和帧表。拖动时间轴可以回看，也可点击「播放」按原始时间间隔播放。「返回实时」跳到最新数据。
- 在帧表按 CAN ID 或十六进制载荷筛选。表格显示当前时间窗中的接收时间、原始字节和已解析字段。
- 「保存记录」将当前的滚动缓存保存成 JSON，「打开记录」可在工作台里回放。缓存最多包含 60 秒内最近的 65,536 个信号采样和 500 条 CAN 帧。暂停时保存的是冻结的缓存。
- 「导出 CSV」导出当前视图时间窗内的信号采样，包含信号名、相对视图右端的毫秒数及采样值。帧数据随 JSON 记录保存。

离线演示和记录回放只需 Python 3 与浏览器。使用串口或 CAN 采集时，按上面的环境准备安装相应驱动，工作台会在页面里报告输入设备错误。

工作台离线回归测试：

```sh
python3 -m unittest discover -s hil/debug_platform -p 'test_*.py'
```

## 换工程（通用化）

1. 复制 `hil_config.json`，改帧头、CRC、字段布局、CAN ID。
2. 若有特殊位压缩字段，在 `protocol/codecs.py` 里加一个 codec 并在配置里标注。
3. 其余框架代码不用动。

## 关键前提

首条闭环断言 **0x110 广播**。云台固件 `Gimbal_Remote_Data_Send()` 需处于启用状态
（已恢复，见提交 70f111c）。

## 协议参考（与固件一致）

- 遥控帧：`0xA9 0x53` + 17 字节载荷 + CRC16(2B，低字节在前)，21 字节。
- MiniPC 帧（uart6 → 视觉）：`0xFF` + mode + pitch 2B + yaw 2B + aim + CRC16 + `0xFE`，11 字节，125Hz。
- CRC16：MCRF4XX（poly 0x1021 反射，init 0xFFFF），check 值 0x6F91。
- 0x110 帧：`[6]` 低 4 位 mode_selection、高 4 位 switch_toggle，`[7]` 链路在线位图。
- mode_selection 取值：LEFT=0 / RIGHT=1 / PAUSE=2 / TRIGGER=4。

## 后续规划

- 路线 B（已完成）：`hil/fake_motor/` 纯 Python 假电机，让被测板不接真电机
  也能闭环。见 `hil/fake_motor/README.md`。
- 路线 C（进行中）：瑞莎 Zero 3W 自托管运行器，先手动跑通真机闭环，
  再接入 GitHub Actions 自动化。见 `多仓管理文档汇总/学习过程文档/Zero3W-HIL部署.md`。
