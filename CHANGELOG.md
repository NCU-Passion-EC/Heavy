# 变更记录（CHANGELOG）

本文件按版本倒序记录 Heavy 机器仓的变更。条目由提交内容归纳，可追溯到对应提交。

版本号遵循语义化版本：`主版本号.次版本号.修订号`。当前处于 `0.x` 阶段，接口与工程结构尚未冻结，允许较快迭代。

---

## v0.1.3

开源化准备 + CI/构建体系修复。仓库转 public 前的收尾：补许可证与社区文档、CI 去 PAT、deploy.sh 去敏感、lcov 2.x 兼容。

### 新增

- **开源化配套文档**：新增 `LICENSE`（MIT）、`README.md`、`CONTRIBUTING.md`、`SECURITY.md`、`THIRD_PARTY_NOTICES.md`。
- **rm-common 子模块同步**：`libs/rm-common` 指针更新到 `2797e02`（rm-common 公开后的最新 main）。

### 修复

- **lcov 2.x 兼容**：删除已废弃的 `--rc lcov_branch_coverage=0`（2.x 升级为 fatal error）；`--extract` 改用 `*/` 前缀 pattern 匹配 geninfo 记录的绝对路径。
- **tests/README.md**：删除「rm-common 私有仓、必须存在 HEAVY PAT」的过时表述。

### 变更

- **CI 去 PAT**：rm-common 转 public 后删除 3 个 workflow 的 7 处 `token:`，改用默认 `github.token` 匿名拉子模块。
- **deploy.sh 去敏感**：`REMOTE_HOST/USER/DIR` 改环境变量传入，删除硬编码 IP 与密码提示。
- 拨盘位置校准为 1.35314；发射参数调整。
- `.gitignore` 移除 `.workbuddy/` 条目，新增忽略各工程 `.settings` 目录。

---

## v0.1.2

云台版本号 CAN 帧上报 + MANIFEST 输出优化。

### 新增

- **云台版本号 CAN 帧上报**：云台在板间总线 CAN2 上新增 `0x150` 低频广播（1Hz，`VERSION_TX_DIV=500`），8 字节机读编码携带 `major/minor/patch` + `BUILD_GIT_SHA8` 前 4 字节 + dirty 标志，底盘/机械臂/上位机可据此识别云台固件版本。实现见 `Gimbal_Version_Data_Send()`，测试覆盖见 `case_version_frame`。

### 变更

- **MANIFEST 输出优化**：firmware 扁平化 + 可读尺寸（KB）+ Release 说明改 Markdown。
- 云台调车改动：摩擦轮中间轮转向 + 0x110 临时停发；发射测试改动。

---

## v0.1.1

### 修复

- **MANIFEST firmware 字段为空**：`size-report.txt` 未随产物上传，导致 MANIFEST 四板 size 缺失；修正产物上传清单。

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
