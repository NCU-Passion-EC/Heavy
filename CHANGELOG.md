# 变更记录（CHANGELOG）

本文件按版本倒序记录 Heavy 机器仓的变更。条目由提交内容归纳，可追溯到对应提交。

版本号遵循语义化版本：`主版本号.次版本号.修订号`。当前处于 `0.x` 阶段，接口与工程结构尚未冻结，允许较快迭代。

---

## 未发布（Unreleased）

### 新增

- **云台版本号 CAN 帧上报**：云台在板间总线 CAN2 上新增 `0x150` 低频广播（1Hz，`VERSION_TX_DIV=500`），8 字节机读编码携带 `major/minor/patch` + `BUILD_GIT_SHA8` 前 4 字节 + dirty 标志，底盘/机械臂/上位机可据此识别云台固件版本。实现见 `Gimbal_Version_Data_Send()`，测试覆盖见 `case_version_frame`。

---

## v0.1.0

首个版本标签，标志"四板可构建 + 四板有 SIL + CD 链路打通"的里程碑。

### 新增

- **CI/CD 发布链路**：`release.yml`（tag 触发全量四板编译 + `make check`，产物四板 `elf/bin/hex/map` + `MANIFEST.json`，`gh` CLI 建 GitHub Release）。
- **版本进固件**：`cmake/version.cmake` 从 `git describe` 生成 `version.h` 与 `BUILD_*` 宏，四板启动可读出版本号。
- **覆盖率门禁**：`coverage.yml` + `coverage-gate.sh`，`gcov`/`lcov` 采集，只卡"相对 main 不回退"，不追 100%。
- **夜间全量回归**：`ci.yml` 打开 cron，`make sanitize`（ASan + UBSan）自动执行。
- **底盘 SIL 套件**：`chassis_test` 覆盖底盘模式状态机、麦轮速度解算、断联保护，消除四板中最后的测试盲区。
- **三仓板间通信**：云台 / 底盘 / 机械臂打通 0x110 / 0x120 / 0x130 / 0x140 四条 CAN 帧，视觉串口补 CRC16，裁判系统接 UART7。

### 修复

- 底盘麦轮四轮目标值误写 `target_pos`（应统一 `target_spe`），导致 RR/LR 速度环失效。
- 底盘遥控档摇杆误用原始值 `ch2/ch3`（应 `std_ch2/std_ch3`），摇杆回中时底盘自行前进。
- 底盘 `Mode_Set` 的 `RISE_MODE` 分支缺 `break`（fallthrough 隐患）。
- `Gimbal_UI_Data_Send` 分频计数器用错（0x110/0x120 频率翻倍）。

### 变更

- CI 由全量编译改为按改动选择性编译（`detect-changes.sh`），并补齐此前遗漏的 Chassis。
- 云台摩擦轮由 3 个改为 6 个（两级各 3）。
- 遥控按键统一走位图宏（`KEY_PRESSED_OFFSET_*`），三仓口径一致。

---

## 历史说明

`v0.1.0` 之前未打标签，以下关键节点供追溯（按时间倒序）：

| 提交 | 说明 |
| --- | --- |
| `d552e3e` | 三仓打通板间通信，视觉串口补 CRC16，裁判系统接 UART7 |
| `5d7bec8` | 引入 SIL（软件在环测试） |
| `82c9ef9` | SIL 之外再加固件自动构建（matrix 编译） |
| `6a113ea` | 云台摩擦轮 3 → 6 |
| `82f6c3f` | 搭建底盘大致框架 |
| `cd590e1` | 生成底盘初始代码 |
