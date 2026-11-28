# tests —— Heavy 仓的 APP 层 SIL 测试

在主机上跑**固件里同一份 APP 层代码**：模式状态机、监控判定、发射流程、手柄解包、
0x0311 打包。不接板子、不接电机、不接遥控器，但走的是真实的 `.c` 文件，
不是"在测试里重写一遍逻辑"。

```
tests/
├── Makefile
├── stub/                 主机侧替身（只为编译通过，不参与固件）
│   ├── hal_compat.h      CAN/UART 句柄、HAL_GetTick 声明
│   ├── main.h usart.h can.h usbd_cdc_if.h   CubeMX 头文件的空壳
│   ├── FreeRTOS.h task.h  只给 TickType_t
│   ├── stub_hal.c        句柄实例 + 可控时基
│   └── stub_hal.h
├── Inc/                  场景搭建接口
│   ├── world_gimbal.h
│   ├── world_manipulator.h
│   └── world_arm.h
└── Src/
    ├── world_gimbal.c        遥控器 / IMU / 视觉 / 电机反馈 / 任务推进
    ├── world_manipulator.c   Remote_Pack + 字节流喂入
    ├── world_arm.c           七个关节反馈 + DMA 发送录制
    ├── gimbal_test.c         Mode_Manager + Monitor + Motor_Control + communication
    ├── manipulator_test.c    esp32_receive + Mode_Manager
    └── arm_link_test.c       manipulator_comm（含与 rm-common 的跨仓闭环）
```

## 快速上手

```sh
cd tests
make check          # 分层检查 + 头文件自包含 + 全部测试（提交前跑这个）
make test           # 只跑测试
make check-layout   # APP 层是否偷用 HAL
make ubsan          # UBSan（受限容器里 ASan 起不来时用这个）
make sanitize       # ASan + UBSan
make clean
```

依赖：gcc、make、`libs/rm-common` 子仓（测试框架 + 协议解码器都从那里来）。
框架缺失时 Makefile 会直接报错并提示更新子仓。

> **CI 注意**：`libs/rm-common` 是**私有**仓，`actions/checkout` 只能拿到本仓的
> `github.token`，跨仓拉子模块会失败。所以 `.github/workflows/ci.yml` 里显式写了
> `token: ${{ secrets.HEAVY }}`：仓库 Settings → Secrets and variables → Actions 里
> 必须存在名为 `HEAVY` 的 PAT，且有 `Heavy` 与 `rm-common` 两个仓的 **Contents: Read** 权限
> （checkout 主仓和子模块用的是同一个 token，权限少一个就有一边拉不下来）。
> token 的值只放 Secrets，任何情况下都不要写进工作流文件。

当前状态：**4 个套件 / 45 个用例 / 436 条断言**，全部通过。

| 套件 | 被测源码 | 关注点 |
| --- | --- | --- |
| `gimbal_test` | `Gimbal/APP/Src/{mode_manager,monitor,motor_config,motor_control,communication}.c` | 三档控制映射、取头模式（云台两轴带电 + 2006 导轨/夹爪开、发射电机关）、遥控断联强制停机、单发门控（**两级共 6 个摩擦轮全部到速才供弹**）、堵转→反转→扣弹、pitch 限位、自瞄 yaw 跨 ±π 缠绕、停止模式发零扭矩帧（含 2006 零电流帧）、两级摩擦轮电流落到各自 CAN 帧；通信层覆盖视觉帧 CRC16 收发（长度/空指针/帧头/帧尾/数据位/CRC 字节序六类拒绝）、0x110/0x140 的逐字节布局、10bit×6 角度打包与饱和、以及三条广播的分频周期 |
| `manipulator_test` | `Manipulator/APP/Src/{esp32_receive,mode_manager}.c` | 17 字节手柄帧解包、坏 CRC/帧头/长度拒绝、连帧、A/B/X 切模式、组合键互斥、电机开关跟随模式 |
| `arm_link_test` | `Custom-Controller/APP/Src/manipulator_comm.c` | 0x0311 帧逐字节布局、**打包 → 云端解码的跨仓闭环**、20ms 限频与 DMA 忙保护、0x0310 补零/截断/分片、夹爪换算。第 7 个 float（index 6）已改预留位，断言必须恒为 0 |
| `chassis_test` | `Chassis/APP/Src/{mode_manager,motor_config,motor_control}.c` | 三档控制（遥控/键鼠/射击）与五模式状态机、各模式电机使能（轮子/抬升）、遥控断联 500ms 强制停机、**麦轮四轮目标统一写 target_spe**（曾 RR/LR 误写 target_pos 且 PID 误读 target_pos，两个错位叠加导致速度环失效）、**摇杆用 std_ch2/std_ch3 标准化值**（曾误用 ch2 原始值，回中时底盘自行前进）、键鼠 ramp 累加驱动四轮目标、抬升模式双使能 |

## CI

`.github/workflows/ci.yml` 三个 job，都通过才算绿：

| job | 做什么 | 耗时 |
| --- | --- | --- |
| `Detect changes` | `git diff` 出改动清单，决定编哪几块板、跑不跑 SIL（规则在 `.github/scripts/detect-changes.sh`） | 几秒 |
| `SIL (host)` | `make check`（分层 + 头文件 + 4 套件）+ `make ubsan` | 十几秒 |
| `Firmware / <板子>` | `cmake --preset Debug` + ninja 交叉编译，matrix 按改动展开 Chassis / Gimbal / Manipulator / Custom-Controller | 1~2 分钟 |

固件产物在 Actions 那次运行的 **Artifacts → `firmware-<项目名>`** 里，包含
`.elf`（调试器用）、`.bin` / `.hex`（直接烧录用）和 `.map`。手动触发
`workflow_dispatch` 会全量编译四块板并额外跑一次 `Extended sanitizers`（ASan + UBSan）。

本机想复现 CI 的全部动作：

```sh
git clone --recurse-submodules <仓库> /tmp/ci_check && cd /tmp/ci_check
(cd tests && make check)
for p in Chassis Gimbal Manipulator Custom-Controller; do
  (cd $p && cmake --preset Debug -B build/ci && cmake --build build/ci --parallel)
done
```

## 关键设计

**用替身挡住 CubeMX，而不是重写 APP 层。**
`main.h`/`usart.h`/`can.h`/`FreeRTOS.h` 在 `stub/` 下有同名空壳，
Makefile 的 include 路径里**没有** `Core/Inc`、`Drivers/`、`Middlewares/`，
所以 `#include "main.h"` 自然落到替身上。APP 层一行都不用改，
编过的就是真代码。

**时间由测试驱动。**
`HAL_GetTick()` 是个可推进的计数器，所以"断联 500ms""堵转 1s""单发间隔 200ms"
这些用例可以在毫秒内跑完，而且结果与机器速度无关。

**任务顺序照抄固件。**
`world_run()` 每个周期（2ms）依次做：`Monitor()`（每 5 周期一次，对齐 10ms 周期）
→ `Motor_Config_Update()` → `Mode_Manager()` → `Motor_Control()`。
Monitor 是 10ms 任务这一事实很重要——只跑两三个周期它根本不会被调用，
相关用例都等满 24ms 以上。

**断言写在行为上。**
不检查 internal static 变量，只看对外可见的结果：模式枚举、`Switch_Var`、
`Detection_Flag`、`Shoot_Heat_Data.bullet_num`、以及假 `RM_Bus_Send` 录下的 CAN 帧。
实现重构不会推翻测试，行为变了才会响。

**跨仓闭环。**
`arm_link_test` 把 Custom-Controller 打出的 69 字节直接喂给云台侧真实使用的
rm-common 解码器，要求 7 个关节角一一对上。两端各测各的只能证明"我按我的理解打包了"。

**分频计数器要能被测试归零。**
四条外发通道都在函数内部做发送分频（`REMOTE_TX_DIV` / `CUSTOM_TX_DIV` / `UIDATA_TX_DIV` /
`MINIPC_TX_DIV`），计数器因此不能写成函数内 `static`：那样相位会从上一个用例带过来，
"5 个周期正好一帧"这类断言会随机差一帧。计数器放在 `communication.c` 的文件作用域，
由 `Gimbal_Communication_Cnt_Reset()` 归零，`world_gimbal_reset()` 里统一调用。
四个计数器必须各管各的——0x110 和 0x120 共用一个的话，两边都会变成约 167Hz。

## 已知债务

`make check-layout` 会把这些列出来，但不作为失败条件：

- `Gimbal/APP/Src/imu.c`：`HAL_TIM_PWM_Start()` 在 APP 里直接开加热 PWM → 应下沉到 BSP。
- `Gimbal/APP/Src/communication.c`：`HAL_UART_Transmit_DMA()` 在 APP 里直接发 → 应下沉到 BSP。
- `Gimbal/APP/Inc/motor_control.h`、`Custom-Controller/APP/Inc/manipulator_comm.h`
  仍包含 CubeMX 的 `can.h`/`usart.h`，导致 APP 头文件离了 HAL 编不过（靠 stub 才编得过）。

## 不覆盖的部分

BSP 层（CAN 队列、串口 DMA、DWT 计时）、IMU 姿态解算（`imu.c`，依赖 BMI088 与
QuaternionEKF 运行环境）、FreeRTOS 调度与优先级、以及任何时序/电气特性。
这些要靠台架和 HIL；SIL 通过 ≠ 可以上电。
