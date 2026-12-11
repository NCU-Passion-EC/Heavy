# Heavy

南昌大学 Passion 战队 RoboMaster 重装机器人电控主仓，承载各个组成部分的固件工程。公共算法与协议实现抽到子仓 [`rm-common`](https://github.com/NCU-Passion-EC/rm-common)（五层架构），本仓负责各板级工程组织、HAL 适配、任务调度与安全策略。

## 四板清单

| 工程 | 板卡 | MCU | 说明 |
| --- | --- | --- | --- |
| `Gimbal/` | 云台板 | STM32F407VGT6 | 云台控制，含 USB 设备栈 |
| `Chassis/` | 底盘板 | STM32F427IIH6 | 底盘运动控制 |
| `Manipulator/` | 机械臂板 | STM32H723ZGT6 | 机械臂关节控制 |
| `Custom-Controller/` | 自定义控制器 | STM32F427IIH6 | 自定义操作端 |

技术栈：STM32F4/H7 + FreeRTOS，2 ms 控制周期；CAN / FDCAN / UART / SPI 通信；CMake + Ninja 构建。

## 目录结构

```
Heavy/
├── Chassis/           底盘板工程
├── Gimbal/            云台板工程（含 deploy.sh 一键烧录）
├── Manipulator/       机械臂板工程
├── Custom-Controller/ 自定义控制器工程
├── libs/rm-common/    公共子仓（submodule，五层架构）
├── tests/             主机侧 SIL 测试（不参与固件构建）
├── hil/               硬件在环（Python 上位机 + 假电机模型）
├── cmake/             跨板 CMake 脚本（含版本生成）
├── docs/              发布流程说明
└── .github/           CI/CD 工作流与脚本
```

## 环境要求

- `arm-none-eabi-gcc`（发行版 `gcc-arm-none-eabi` 或 STM32CubeIDE 自带工具链）
- `libnewlib-arm-none-eabi`（syscalls/printf 链接需要）
- `cmake` ≥ 3.20、`ninja-build`

## 快速开始

```sh
# 递归 clone（子仓 rm-common 会一并拉取）
git clone --recurse-submodules https://github.com/NCU-Passion-EC/Heavy.git
cd Heavy

# 已 clone 但缺子模块时：
git submodule update --init --recursive

# 主机侧静态检查 + SIL 测试
(cd tests && make check)

# 编译某块板
(cd Gimbal && cmake --preset Debug -B build/ci && cmake --build build/ci --parallel)
```

四板交叉编译可依次替换上面的 `Gimbal` 为 `Chassis` / `Manipulator` / `Custom-Controller`。

## 测试与 CI

- `(cd tests && make check)`：分层边界检查 + 头文件自包含 + SIL 测试套件（全开 `-Werror`）
- `(cd tests && make ubsan)`：未定义行为 sanitizer
- `(cd tests && make sanitize)`：ASan + UBSan（夜间/手动）
- `(cd tests && make coverage)`：覆盖率报告（PR 门禁只卡"相对 main 不回退"）

CI 工作流：`ci.yml`（按改动选择性编译 + SIL）、`coverage.yml`（覆盖率门禁）、`release.yml`（tag 触发四板全量编译 + MANIFEST + GitHub Release）。

## 烧录

`Gimbal/deploy.sh` 提供"编译 → 传输 → J-Link 烧录 → 复位"一键流程，目标机与账号通过环境变量配置（默认走 SSH 密钥免密），详见脚本头部注释。

## 硬件在环（HIL）

`hil/` 为硬件在环测试：真板 + Python 上位机 + 纯 Python 假电机物理模型，链路"遥控 → 云台 PID → 控制帧 → 假电机 → 反馈"闭环。硬件端只接假电机，不接带机械结构的真电机。入口见 `hil/` 内模块（`python3 -m hil --help`）。

## 版本与发布

- 版本号只体现在 git tag 上，编译时由 `cmake/version.cmake` 从 `git describe` 自动生成。
- 发布流程见 `docs/发布流程.md`；变更记录见 `CHANGELOG.md`。

## 许可

自有代码 MIT（见 `LICENSE`）。随仓分发的第三方组件许可见 `THIRD_PARTY_NOTICES.md`。
