# 瑞莎 Zero 3W 自托管 HIL 运行器部署（路线 C）

本文档记录如何在**瑞莎（Radxa）Zero 3W** 上把 HIL 测试框架跑起来，作为
GitHub Actions 自托管 runner 的**第一步：手动跑通真机闭环**。

> 目标：先手动在板子上把「遥控注入 → 被测板 → 假电机反馈」链路跑通，
> 确认环境与接线都正确，再谈接入 GitHub Actions 自动化（后续单独文档）。

---

## 1. 为什么选 Zero 3W 而不是树莓派

- Zero 3W 跑 Linux（Radxa OS，Debian 系），四核 Cortex-A55，性能足够跑
  `pyserial` + `python-can` 的 HIL 框架；
- 体积小、便宜、有 Wi-Fi 6，可无头（headless）远程 SSH 操作；
- **关键约束**：Zero 3W 的 40pin GPIO **没有引出 CAN 引脚**，也没有原生
  USB-CAN 芯片，因此 **CAN 必须走 USB 适配器**（复用你现有的 USB-CAN）。

## 2. 接线方案（已确认：全走 USB）

```
被测板（云台/底盘）
  ├── VT13 图传串口 (huart6, 115200, 3.3V TTL)
  │        │ USB-TTL 转接器
  │        ▼
  │   Zero 3W USB3.0 Host 口
  │
  └── CAN2 / CAN1 (1Mbps)
           │ USB-CAN 适配器
           ▼
       Zero 3W 另一个 USB 口（USB2.0 OTG 或 HUB 分出）
```

- **USB-TTL**：串口注入遥控帧（`/dev/ttyUSB0` 或 `/dev/ttyACM0`）。
- **USB-CAN**：假电机与被测板同挂这条总线；`python-can` 通过 slcan 或
  socketcan 访问。

> 如果 USB 口不够（Zero 3W 只有 1 个 USB3.0 Host + 1 个 USB2.0 OTG），
> 加一个 USB HUB 即可。或者 UART 改走 40pin 板载 UART（后续可选）。

## 3. 第一步：刷系统

1. 从 Radxa 官网/文档下载 Radxa OS（Debian）镜像，烧到 microSD 卡
   （用 balenaEtcher 或 `dd`）。
2. 上电，用 Micro HDMI + 键盘，或通过路由器查到 IP 后 SSH 登录
   （默认用户 `radxa`，密码 `radxa`，首次登录会提示改密码）。
3. 联网：`sudo nmtui` 连 Wi-Fi，或插网线。

## 4. 第二步：同步 HIL 代码到板子

把 `Code/Heavy/hil/` 整个目录同步过去（scp / rsync / git clone 均可）：

```sh
# 在 PC 上（假设 Zero 3W 的 IP 是 192.168.x.x）
rsync -av --exclude .venv --exclude __pycache__ \
  Code/Heavy/hil radxa@192.168.x.x:~/hil/
```

> 板子上需要 `hil/` 的父目录结构能 `python -m hil` 跑起来，即把 `hil` 目录
> 放在某个目录下（如 `~/heavy/`），然后在 `~/heavy/` 里执行命令。

## 5. 第三步：一键部署环境

板子上，进入 `hil/` 所在父目录，运行部署脚本：

```sh
chmod +x hil/setup_runner.sh
./hil/setup_runner.sh
```

脚本会：装系统依赖 → 建 venv → 装 pyserial/python-can → 配 udev 免 sudo
→ 写 can0 的 systemd 配置 → 跑一次离线自测。

> 想先看看脚本会做什么，用 `./hil/setup_runner.sh --dry-run`。

## 6. 第四步：确认设备

```sh
lsusb                                   # 看 USB-CAN / USB-TTL 是否被识别
dmesg | tail -30                        # 看内核日志，找 tty 设备名
ls -l /dev/ttyUSB* /dev/ttyACM*         # 串口设备
```

- 串口设备：`/dev/ttyUSB0` 或 `/dev/ttyACM0`（取决于转接器芯片）。
- USB-CAN：常见是 slcan（CDC-ACM 串口转 CAN），需要手动绑定。

## 7. 第五步：拉起 CAN

你的 USB-CAN 适配器决定用哪种方式，二选一：

### 7a. slcan 方式（大多数 USB-CAN 转接器）

```sh
# 把串口设备绑定成 slcan0，-s8 8Mbps 时钟 / -S 1000000 1Mbps
sudo slcand -o -s8 -S 1000000 /dev/ttyACM0 slcan0
sudo ip link set up slcan0
# 验证
candump slcan0
```

### 7b. socketcan 方式（内核自带 CAN 驱动）

如果适配器是内核原生 socketcan 设备，直接：

```sh
sudo ip link set can0 type can bitrate 1000000
sudo ip link set up can0
```

> 我们的 `hil_config.json` 里 CAN 通道默认是 `can0`，实际运行时用
> `--can slcan0` 或 `--can can0` 指定真实通道名即可。

## 8. 第六步：跑真机 HIL

### 8a. 独立起假电机（被测板不接真电机也能闭环）

```sh
# 在 hil 父目录下，用 venv 的 python
.venv/bin/python -m hil --fake-motor --board gimbal --can slcan0
```

保持这个进程跑着，它会在 CAN 上监听控制帧并回传反馈帧。

### 8b. 端到端闭环用例（串口 + CAN 都要接）

```sh
.venv/bin/python -m hil.cases.motor_loop /dev/ttyUSB0 slcan0 socketcan gimbal
```

### 8c. 首条闭环（遥控 → 0x110 广播）

```sh
.venv/bin/python -m hil.cases.remote_to_can /dev/ttyUSB0 slcan0
```

## 9. 故障排查

| 现象 | 可能原因 | 处理 |
|---|---|---|
| `No module named 'can'` | venv 没装依赖 | `./hil/setup_runner.sh` 重跑，或 `.venv/bin/pip install pyserial python-can` |
| `/dev/ttyUSB0` 不存在 | USB-TTL 没识别 | `dmesg | tail` 看内核是否报设备；换 USB 口 |
| `Permission denied` 打开串口 | 没加 udev 规则 | 重跑部署脚本第 4 步，或 `sudo chmod 666 /dev/ttyUSB0` |
| `Unknown interface "slcan"` | python-can 缺 slcan 后端 | 确认 `python3-can` 已装；`pip show python-can` |
| 假电机没回反馈 | CAN 通道名不对 | 用 `--can slcan0` 而非 `can0`；`candump` 确认有控制帧 |
| 控制帧/反馈帧 ID 冲突 | 同一总线接了真电机 | 拔掉真电机，假电机与被测板独占该总线 |

## 10. 下一步（自动化，尚未做）

跑通手动链路后，再决定：
- **方案 X**：把 Zero 3W 注册成 GitHub Actions self-hosted runner，push 即自动跑；
- **方案 Y**：本地 systemd timer 定时跑，不依赖 GitHub。

这两个方案会单独出文档，不在此处展开。
