#!/usr/bin/env bash
# =============================================================================
# 瑞莎 Zero 3W —— HIL 自托管运行器一键部署脚本（路线 C 第一步：手动跑通）
#
# 作用：把 Zero 3W 配成能跑 HIL 测试框架的环境：
#   1. 安装系统依赖 + Python 依赖（pyserial / python-can）
#   2. 建 Python 虚拟环境 venv
#   3. 配置 USB 串口 / USB-CAN 的设备权限（免 sudo）
#   4. 提供 can0 的 systemd 网络配置（开机自动拉起 1Mbps CAN）
#   5. 跑一次离线自测，确认框架在板子上能跑
#
# 用法（在板子上，代码已同步过来后）：
#   chmod +x setup_runner.sh
#   ./setup_runner.sh
#
# 说明：
#   - 本脚本针对 Radxa OS（Debian 系），apt 可用。Ubuntu/Debian 亦适用。
#   - 全程只做"环境准备"，不碰被测板，不碰固件。
# =============================================================================
set -euo pipefail

# 是否真执行（--dry-run 只看不跑）
DRY_RUN=0
if [[ "${1:-}" == "--dry-run" ]]; then
  DRY_RUN=1
  echo "[dry-run] 只打印将执行的命令，不实际执行"
fi

run() {
  echo "$ $*"
  [[ $DRY_RUN -eq 1 ]] && return 0
  "$@"
}

echo "=============================================================="
echo " HIL 运行器环境部署 · 目标：瑞莎 Zero 3W（Radxa OS / Debian）"
echo "=============================================================="
echo

# ---------- 0. 系统更新 ----------
echo "[1/6] 更新 apt 并安装系统依赖"
run sudo apt-get update
run sudo apt-get install -y \
    python3 python3-pip python3-venv \
    can-utils iproute2 \
    usbutils

# ---------- 1. 创建虚拟环境 ----------
echo
echo "[2/6] 创建 Python 虚拟环境 venv"
# 脚本所在目录即 hil 父目录（Code/Heavy），venv 放这里
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
VENV_DIR="$SCRIPT_DIR/.venv"
if [[ -d "$VENV_DIR" ]]; then
  echo "  venv 已存在：$VENV_DIR"
else
  run python3 -m venv "$VENV_DIR"
fi

# ---------- 2. 安装 Python 依赖 ----------
echo
echo "[3/6] 安装 Python 依赖（pyserial / python-can）"
run "$VENV_DIR/bin/pip" install --upgrade pip
run "$VENV_DIR/bin/pip" install pyserial python-can

# ---------- 3. USB 设备权限（免 sudo） ----------
echo
echo "[4/6] 配置 USB 串口 / USB-CAN 设备权限（udev）"
UDEV_RULES="/etc/udev/rules.d/99-hil-devices.rules"
RULE_CONTENT='
# USB 串口（CH340/CP210x/FTDI 等）—— 加入 dialout 组即可访问
SUBSYSTEM=="tty", KERNEL=="ttyUSB*", MODE="0666"
SUBSYSTEM=="tty", KERNEL=="ttyACM*", MODE="0666"
# USB-CAN（slcan 常见走 ttyACM/ttyUSB；socketcan 设备本身无需）
SUBSYSTEM=="net", KERNEL=="can*", MODE="0666"
'
if [[ $DRY_RUN -eq 0 ]]; then
  echo "$RULE_CONTENT" | sudo tee "$UDEV_RULES" > /dev/null
  sudo udevadm control --reload-rules
  sudo udevadm trigger
  echo "  已写入 $UDEV_RULES 并重载 udev"
else
  echo "  将写入 $UDEV_RULES"
fi

# ---------- 4. can0 systemd 配置（开机自动拉起 1Mbps） ----------
echo
echo "[5/6] 配置 can0（1Mbps）开机自启"
NETDEV_DIR="/etc/systemd/network"
CAN_NETDEV="$NETDEV_DIR/can0.netdev"
CAN_NETWORK="$NETDEV_DIR/can0.network"
NETDEV_CONTENT='[NetDev]
Name=can0
Kind=can
MTUBytes=16

[CAN]
BitRate=1000000
'
NETWORK_CONTENT='[Match]
Name=can0

[Network]
ConfigureWithoutCarrier=yes
'
if [[ $DRY_RUN -eq 0 ]]; then
  sudo mkdir -p "$NETDEV_DIR"
  echo "$NETDEV_CONTENT" | sudo tee "$CAN_NETDEV" > /dev/null
  echo "$NETWORK_CONTENT" | sudo tee "$CAN_NETWORK" > /dev/null
  echo "  已写入 $CAN_NETDEV 与 $CAN_NETWORK"
  echo "  注意：can0 的底层接口名取决于你的 USB-CAN 适配器"
  echo "  （slcan 需先 slcand 绑定 ttyACM0 -> slcan0；见文档）"
else
  echo "  将写入 $CAN_NETDEV / $CAN_NETWORK"
fi

# ---------- 5. 离线自测 ----------
echo
echo "[6/6] 跑离线自测（验证框架在板子上可运行）"
if [[ $DRY_RUN -eq 0 ]]; then
  # 在 hil 的父目录（Code/Heavy）下运行统一入口
  cd "$SCRIPT_DIR"
  "$VENV_DIR/bin/python" -m hil --offline-only || {
    echo "  ⚠ 离线自测有失败项，请检查上方输出"
    exit 1
  }
else
  echo "  将运行：$VENV_DIR/bin/python -m hil --offline-only"
fi

echo
echo "=============================================================="
echo " 部署完成 ✓"
echo
echo " 后续步骤："
echo "   1. 确认 USB 设备：lsusb / dmesg | tail"
echo "   2. 找到串口与 CAN 设备：ls /dev/ttyUSB* /dev/ttyACM*"
echo "   3. （若用 slcan）绑定：sudo slcand -o -s8 -S 1000000 /dev/ttyACM0 slcan0 && sudo ip link set up slcan0"
echo "   4. 跑真机用例（见 多仓管理文档汇总/学习过程文档/Zero3W-HIL部署.md）"
echo "=============================================================="
