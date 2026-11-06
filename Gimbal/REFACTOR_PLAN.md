# Gimbal 改进规划（方案稿，待确认）

> **状态**：仅为规划文档，**未改动任何源码、CubeMX 配置或 `.ioc`**。确认后再按阶段实施。
> **目标**：把 Gimbal 做成后续 Manipulator 等工程的样板框架。
> **范围**：只涉及 `Gimbal/` 的自研代码（`APP/`、`BSP/`、`CMakeLists.txt`）与 CubeMX 配置；
> 不改 `libs/rm-common`（含 submodule 指针）、不动 `Custom-Controller`、不动 `Manipulator`、
> **不手改 CubeMX 生成文件**。
> **约定**：文中凡涉及 CubeMX 生成代码的部分，一律只写「在 CubeMX 里怎么配」，不写生成代码怎么改。

---

## 0. 现状与问题清单

| # | 问题 | 证据 | 影响 | 优先级 |
|---|---|---|---|---|
| 1 | ISR 里做完整解包并直接写全局，任务无锁读 | `bsp_usart.c:88-135`、`bsp_can.c:105-147`；`Remote_Pack`(95B packed)、`minipc_rx`、电机反馈、`Gimbal_Target_Angle`、`Switch_Var` 均为裸全局 | 可读到半新半旧/撕裂的数据；921600 下 ISR 偏长，DMA 重启被推迟 | P0 |
| 2 | 初始化分散在任务体、顺序不确定 | `APP_Tasks.c:27` 的 `Motor_Config_Init`、`:40-41` 的 `BSP_CAN_Init`/`BSP_USART_Init`；`freertos.c:140-152` 五个任务同批创建 | 首帧遥控/反馈可能早于配置初始化 | P0 |
| 3 | 任务优先级与 2ms 软实时 | `freertos.c:52-84`：IMU=Realtime(48)，其余四个全 Normal(24)；IMU 每 1ms 跑 SPI+EKF | 2ms 控制周期只是软实时，被 IMU 挤压 | P1 |
| 4 | CAN 入队用全局 `__disable_irq()`（PRIMASK） | `bsp_can.c:202-205`、`:237-250` | 连 SysTick 和 921600 串口一起屏蔽，每帧关两次 | P2 |
| 5 | BSP 反向依赖 APP | `bsp_can.c:15` include `motor_config.h` 并写 `Pitch_Motor`；`bsp_usart.c:12` include `communication.h` | BSP 不可复用，样板价值打折 | P3 |
| 6 | 可观测性缺口 | `freertos.c:104-109` 栈溢出 Hook 为空；`configASSERT` 为关中断死循环；无 IWDG | 现场故障难定位 | P2/P3 |
| 7 | 构建契约与文档不一致（非 CubeMX） | `CMakeLists.txt:100-108` 注释称「protocol 强依赖 HAL」并把 `STM32_Drivers` PUBLIC 链给 `rm_protocol`/`rm_utility` | 复制到 H7 工程会带入 F4 HAL 头路径 | P3 |
| 8 | 注释与代码矛盾、死代码 | `motor_control.c:222` 注释「先给 0 力矩」但实发 PID 输出；`communication.c` 四个发送函数零调用；`mode_manager.c` 的 `INIT_MODE` 分支从未进入 | 维护时误判 | P3 |

**已核实的前置事实**

- `FreeRTOSConfig.h:75,79,76`：`configUSE_MUTEXES=1`、`configUSE_COUNTING_SEMAPHORES=1`、`configUSE_RECURSIVE_MUTEXES=1`、`configQUEUE_REGISTRY_SIZE=8`；`:92-95` 软件定时器已开；`:125` 使用 `heap_4`；`:71` `configTOTAL_HEAP_SIZE=15360`。
  → **队列/互斥量/信号量的编译开关早就使能，不需要为此改 CubeMX，缺的只是「使用」。**
- `freertos.c:122-160` 已预留 `RTOS_MUTEX / RTOS_SEMAPHORES / RTOS_QUEUES / RTOS_EVENTS` 四个用户区，供 CubeMX 生成 IPC 对象创建代码。
- NVIC：`.ioc:143-151,168-170` 与生成码一致，**USART1/3/6、CAN1/2 RX+TX、各 DMA Stream 全部优先级 5**；`FreeRTOSConfig.h:143` 的 `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5`，**恰好零裕度**。
- DMA：所有 USART 的 DMA 都是 `DMA_NORMAL`（非 Circular），由 IDLE 回调里重启接收；`DMA2_Stream2`(USART1_RX) 仲裁优先级为 `LOW`。
- 内存：`Gimbal.map` 中 `_ebss = 0x20007b00`（BSS 约 31KB，含 15KB `ucHeap`），链接脚本 RAM=128KB，余量约 90KB；提高 FreeRTOS 堆没有压力。

---

## 1. 改进原则与阶段

1. **一次只迁一类数据**，每阶段单独可编译、可上电、可回退。
2. **先立地基，再迁数据**：所有 IPC 对象在调度启动前创建完毕，任务体只跑周期循环。
3. **公共仓零改动**：本方案不改 `rm-common` 任何一行，也不更新 submodule 指针。
4. **CubeMX 改动集中做一次**，重生成后立即复核关键参数；生成文件一律不手改。
5. **每一步有量化验收**，不靠「感觉变稳了」。

| 阶段 | 主题 | 主要产出 | 可独立验收 |
|---|---|---|---|
| P0 | 地基 | 统一 Init、IPC 对象集中创建、启动就绪门闩、可观测性 | 编译通过、启动时序确定 |
| P1 | 输入侧 IPC | 新增 Input_Task；ISR 只搬运+通知；输入快照队列 | 断流/错帧行为不退化 |
| P2 | 任务间 IPC | 目标/模式快照队列、单写者、互斥量示范 | 2ms 周期抖动下降 |
| P3 | 输出侧与保护 | PRIMASK → RTOS 临界区、TX 通知兜底、可选 IWDG | CAN 计数对齐 |
| P4 | 清理与样板化 | 分层正名、死代码、注释、CMake 契约 | 文档与代码一致 |

---

## 2. IPC 引入设计（重点）

### 2.1 三条硬约束

1. **ISR 不能用互斥量**。所有要跨 ISR/任务的数据，只能用 `...FromISR` 系列（任务通知、`xQueueSendFromISR`、`xStreamBufferSendFromISR`）或短临界区 + 快照。
2. **调用 `FromISR` API 的中断，优先级数值必须 ≥ `LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（当前 5）**。当前全部外设 IRQ 恰为 5，合法但没有余量；把某个 IRQ 提到 3/4 而不改这个宏，会直接触发 `configASSERT` 死循环。
3. **`configASSERT` 当前实现是关中断死循环**（`FreeRTOSConfig.h:155`），任何 IPC 使用错误都会表现为「整机卡死」。P0 需要先把断言/溢出变成可观测状态。

### 2.2 机制选型表

| 数据 / 事件 | 生产者 | 消费者 | 选用机制 | 理由 |
|---|---|---|---|---|
| 串口原始帧：DR16 18B / VT13 ≤512B / MiniPC 14B | UART+DMA IDLE ISR | Input_Task | **双缓冲 + `vTaskNotifyGiveFromISR`**（推荐）；备选 `xStreamBufferSendFromISR` | ISR 不拷贝大帧、不拿锁；保持 DMA 重启及时 |
| 解包后的输入快照（`Remote_Pack_t` + `minipc_rx`） | Input_Task | Mode_Task | **长度 1 队列 + `xQueueOverwrite`** | 单生产单消费、只关心最新完整快照 |
| 目标/模式/开关快照（`Gimbal_Target_Angle_t`、`Switch_Var`、`Control_Mode`） | Mode_Task | Control_Task | **长度 1 队列 + `xQueueOverwrite`** | 消除两任务双向写，保证向量完整性 |
| 电机反馈（CAN RX，约 1kHz） | CAN RX ISR | Control_Task | ISR 解包到单缓冲 + `xTaskNotifyFromISR`，任务侧短临界区取快照 | 逐帧入队会爆；高频数据用「通知+快照」 |
| IMU 姿态（1ms） | IMU_Task | Control_Task | 长度 1 队列 `xQueueOverwrite` | 高频、只关心最新值 |
| `Shoot_Heat_Data` / 调试统计 / 日志缓冲 | 多个任务 | Monitor_Task | **互斥量** | 多写者、低频、纯任务上下文，可演示优先级继承 |
| 一次性事件（DMA/发送完成、初始化完成） | ISR / 任务 | 等待方 | **二值信号量**或任务通知（二选一） | 事件同步语义 |
| 输入帧到达计数 | ISR | Input_Task | **计数信号量**（与任务通知二选一，不要同处都用） | 演示计数信号量；允许少量帧积压 |
| 启动就绪门闩（遥控首帧 + IMU 就绪 + CAN 首帧反馈） | 各任务 | Control_Task | **事件标志组** | 多条件汇合，替代分散的 `Dial_Init_Flag` 等 | 

### 2.3 明确「不引入 IPC」的两处

- **CAN 发送队列保留现有自研 lock-free 环形队列**（`bsp_can.c:19-33`）。理由：TX 完成中断里要立即补帧，互斥量不能在 ISR 使用；改用 FreeRTOS 队列会引入堆操作与不确定性，反而更差。只把临界区实现从 PRIMASK 换成 RTOS 临界区。
- **高频反馈不逐帧入队**。CAN 反馈与 IMU 都是 1kHz 量级，用「最新值快照」语义，不用 FIFO 堆积。

### 2.4 规避优先级反转与死锁的规则

1. 互斥量只在任务上下文获取；锁内不调 HAL/DMA、不做浮点密集运算、不嵌套拿第二把锁。
2. 高优先级 Control_Task 不长期持锁；`Shoot_Heat_Data` 这类锁的持有时间控制在微秒级。
3. 所有「只关心最新值」的通信统一用长度 1 + `xQueueOverwrite`，消费端不阻塞等待，避免背压把控制周期拖长。
4. 所有 IPC 对象在调度启动前创建并集中持有句柄；禁止在任务循环里动态创建/删除。
5. 新建队列数不超过 `configQUEUE_REGISTRY_SIZE=8`；超出时把该值在 CubeMX 里调大（只影响调试器可视化）。
6. 任务通知与计数信号量在同一条通路上**只选一种**，避免重复唤醒导致「一次帧、两次处理」。

### 2.5 内存预算

- 现状：`heap_4`，`configTOTAL_HEAP_SIZE=15360`；5 个动态任务（512/1024/512/1024/512B ≈ 3.5KB）+ timer 任务（1024B）+ timer 队列，粗估已用约 5KB。
- 新增：3 个输入通路通知/队列（约 0.3KB）、2 个长度 1 快照队列（约 0.2KB）、2 个互斥量（约 0.2KB）、1 个事件组、1 个计数信号量、Input_Task 栈（512~768B）→ 合计约 2~3KB。
- 结论：15KB 勉强够但无裕度；**建议 CubeMX 把堆提到 20480（20KB），若后续要加 UI/日志则 24576（24KB）**。RAM 余量充足，`.bss` 增加 5~9KB 无压力。

---

## 3. 分阶段方案

### P0 地基（先做，不涉及 CubeMX 代码）

1. 建立统一的 `Gimbal_System_Init()`：集中创建所有队列、互斥量、信号量、事件组并持有句柄；把现在散在任务体里的 `Motor_Config_Init()`、`BSP_CAN_Init()`、`BSP_USART_Init()` 收归到调度启动前，任务体只保留周期循环。
2. 建立**启动就绪门闩**（事件标志组）：遥控首帧 / IMU 初始化成功 / CAN 收到首帧反馈，三位齐备前 Control_Task 只输出零力矩，替代靠 `Switch_Var` 隐式兜底。
3. 让栈溢出 Hook 与 `configASSERT` 的失败可观测（置故障标志 + 停机），避免「静默死循环」。
4. **验收**：冷启动 20 次，模式初值、`Dial_Init_Flag`、首帧反馈时序一致；调试器可见所有 IPC 句柄非空。

### P1 输入侧 IPC

1. CubeMX 新增 `inputTask`（见 4.1 第 2 条）。
2. `bsp_usart.c` 的 `RxEventCallback` 改为：切换双缓冲 → 重启 DMA → `vTaskNotifyGiveFromISR` 唤醒 Input_Task；**解包与写 `Remote_Pack`/`minipc_rx` 全部移到 Input_Task**。`HAL_UART_ErrorCallback` 的重启逻辑保留。
3. Input_Task 解包后，用长度 1 队列 `xQueueOverwrite` 发布输入快照；Mode_Task 改为从队列取快照。
4. 保留现有 DR16 长度+量程校验、`Size` 实参、`rc_frames>0` 才刷时间戳、两级超时衰减，行为不变。
5. **验收**：① 921600 下连跑 30min，逻辑分析仪看相邻帧间隔无漂移、无 68B 短帧；② 拔插遥控线，80ms 衰减与 500ms 停机行为与 `DEBUG_LOG.md` 第六节一致；③ ISR 执行时间（DWT 打点）明显下降。

### P2 任务间 IPC

1. `Switch_Var`、`Gimbal_Mode`、`Control_Mode` 收归 **Mode_Task 单写者**，随目标快照一起发给 Control_Task；清理 `motor_control.c`/`mode_manager.c` 里对 `Switch_Var` 的反向写入。
2. `Gimbal_Target_Angle_t` 改为长度 1 快照队列投递；`Motor_Target_Output()` 与 `Gimbal_Data_Update()` 只操作本地快照，不再读写跨任务全局。
3. 用互斥量保护 `Shoot_Heat_Data`（裁判/视觉/控制多方写），作为互斥量的首个示范；Monitor_Task 用 `uxTaskGetStackHighWaterMark` 与队列高水位做运行态上报。
4. IMU → Control 也改为长度 1 队列，消除 `Gimbal_IMU_Yaw` 等跨任务裸全局。
5. **验收**：① 2ms 控制周期抖动（DWT/逻辑分析仪）比改造前下降；② 各任务栈高水位余量 >25%；③ 模式快速来回切换无角度跳变（现有 `Gimbal_Data_Update()` 的非活动目标同步逻辑保持不变）。

### P3 输出侧与保护

1. `bsp_can.c` 的 `__get_PRIMASK/__disable_irq/__set_PRIMASK` 换成 `taskENTER_CRITICAL()/taskEXIT_CRITICAL()`（基于 BASEPRI，只屏蔽 5~15 级中断，不再屏蔽 SysTick 之外的 0~4 级）；`__DMB()` 与 `volatile head/tail` 保留。
   - 注意：BASEPRI 只屏蔽优先级数值 ≥5 的中断，当前所有外设 IRQ 都是 5，所以有效；**若日后把某 IRQ 提到 3/4，该临界区将不再对其生效**，两者必须一起评估。
2. TX 完成回调可选增加 `vTaskNotifyGiveFromISR` 唤醒兜底任务，替代/补充 `BSP_CAN_Tx_Process()` 每周期轮询（建议保留轮询作为二次保险）。
3. 可选启用 IWDG：由 Monitor_Task 汇总各任务心跳后统一喂狗，任何任务卡死都能复位。
4. **验收**：`CAN_Tx_Sent_Cnt ≈ CAN_Tx_Complete_Cnt`、`Drop/Fail` 不增长；总线断开再恢复能自愈；`make check`（公共仓）仍全绿。

### P4 清理与样板化

1. 把 `BSP` 里的业务绑定抽到独立板级配置头（CAN ID 表、串口句柄表），消除 `BSP → APP` 的 include；`bsp_can.c` 的 RX 分发改为回调表或把解包上移到装配任务。
2. 修正 `motor_control.c:222` 的注释、移除零调用发送函数与不可达 `INIT_MODE` 分支。
3. `CMakeLists.txt:100-108`：修正注释，把 `STM32_Drivers` 换成 `stm32cubemx` 这一类只提供头路径的目标，为 H7 复用扫清障碍。
4. 输出一份 `Gimbal/ARCHITECTURE.md`，把「任务表 + IPC 对象表 + 数据所有权表」固化成机械臂可直接照抄的模板。

---

## 4. CubeMX 配置清单（只写怎么配，不写生成代码）

> 打开 `Gimbal.ioc`，以下改动**建议一次性做完再 Generate Code**，避免多次重生成反复核对。

### 4.1 必须改动

| # | 位置 | 操作 | 原因 |
|---|---|---|---|
| 1 | `Middleware → FREERTOS → Config parameters → Kernel settings` → `TOTAL_HEAP_SIZE` | `15360` → **`20480`**（若后续加日志/UI 则 `24576`） | 新增队列、互斥量、事件组与 Input_Task 都要从 `heap_4` 取内存 |
| 2 | `Middleware → FREERTOS → Tasks and Queues` | 新增一个任务：`inputTask`；**Priority：AboveNormal**，**Stack Size：256~384 Words**，**Entry Function：`Input_Task`**，**Code Generation Option：As weak** | 把解包从 ISR 搬到任务上下文；`As weak` 与现有 4 个任务保持一致，重生成不覆盖 `APP_Tasks.c` 里的实体 |
| 3 | 同上，修改 `controlTask` | **Priority：Normal → AboveNormal**（CMSIS 约 32；`imuTask` 保持 Realtime 48） | 让 2ms 控制周期不再和 Mode/Monitor 同级轮转；不要提到与 IMU 同级，避免 1ms IMU 被饿死 |
| 4 | 同上，复核栈 | `controlTask` / `modeTask` 建议 `256` → `384` Words；其余保持 | 队列快照与后续调试输出会增加栈用量；`configCHECK_FOR_STACK_OVERFLOW=2` 已开 |
| 5 | `Middleware → FREERTOS → Tasks and Queues` 的 **Queues / Mutexes / Semaphores / Events** 分区 | 按 2.2 表添加：输入快照队列、目标快照队列、IMU 快照队列（长度均 1）、`Shoot_Heat` 互斥量、二值/计数信号量、启动就绪事件组 | CubeMX 会把对象创建代码生成到 `freertos.c` 的 `RTOS_QUEUES / RTOS_MUTEX / RTOS_SEMAPHORES / RTOS_EVENTS` 用户区，重生成可保留；**不要手写这几个区** |
| 6 | `Middleware → FREERTOS → Config parameters` → `QUEUE_REGISTRY_SIZE` | 若新建队列/信号量总数超过 8，把 `8` → `12` | 只影响调试器里按名字查看对象，不影响功能 |
| 7 | `System Core → NVIC → NVIC` 中断表 | **保持所有外设 IRQ 抢占优先级 = 5**（USART1/3/6、CAN1_RX0/TX、CAN2_RX0/TX、各 DMA Stream、OTG_FS），**不要改成 3/4** | `LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5`，凡调用 `FromISR` API 的中断优先级数值必须 ≥5；当前零裕度但合法 |
| 8 | `System Core → NVIC → Priority Group` | 保持 `NVIC_PRIORITYGROUP_4`（4 位抢占优先级） | 与 `configPRIO_BITS=4` 配套 |

### 4.2 建议改动（不改也能跑）

| # | 位置 | 操作 | 说明 |
|---|---|---|---|
| 1 | `System Core → DMA → USART1_RX (DMA2_Stream2) → Priority` | `LOW` → **`HIGH` 或 `VERY_HIGH`** | 921600 是最快链路；这是 **DMA 仲裁优先级**，不是 NVIC 优先级，改动不影响 `FromISR` API 合法性 |
| 2 | `System Core → DMA → 各 USART 请求 → Mode` | **保持 `Normal`，不要改成 `Circular`** | 现有 `ReceiveToIdle_DMA` 在 IDLE 回调里重启接收，改 Circular 会与「先切缓冲、再重启」的新逻辑冲突 |
| 3 | `Connectivity → USART1 / USART3 / USART6` | 重生成后逐项复核：USART1 `921600 8N1`、USART3 `100000 / 9 Bits + Even / 1 Stop`、USART6 `115200` | `REMOTE_CHANGES.md` 记录过 DR16 停止位被重生成改回 2 位的历史 |
| 4 | `Connectivity → CAN1 / CAN2 → NVIC Settings` | 保持 **CAN1/CAN2 TX interrupts 使能、优先级 5**；`TransmitFifoPriority (TXFP) = ENABLE` | CAN 软件队列依赖 TX 完成中断补帧；TXFP 必须保持按请求顺序发送 |
| 5 | `Connectivity → CAN1 / CAN2 → Parameter Settings` | 复核 `NART` / 自动重传与生成结果是否一致 | `.ioc` 的 `NART=ENABLE` 与生成码里 `AutoRetransmission` 的语义需要重生成后确认，避免总线掉线时邮箱永不空 |
| 6 | `System Core → IWDG`（P3 可选） | 使能，窗口按 20~50ms 量级设置 | 喂狗统一由 Monitor_Task 汇总心跳后执行；未做心跳前先不要开 |
| 7 | `Timers → 预留一个 32 位 TIM`（P3 可选） | 作为 run-time stats 时基 | 用于量化 2ms 周期抖动与各任务 CPU 占用，验证 P2/P3 效果 |

### 4.3 关于「提高 USART1 抢占优先级」的取舍

`REMOTE_CHANGES.md` 第六节曾建议把 `USART1_IRQn` 提到 3~4 以减少 921600 丢字节。**引入 IPC 后这个改动要慎重**：

- 若只改 NVIC 优先级到 3/4，而 `LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 仍是 5，则该 ISR 里的 `vTaskNotifyGiveFromISR` / `xQueueSendFromISR` 属于非法调用，会触发 `configASSERT` 死循环。
- 若两者一起改（CubeMX 的 `FREERTOS → Config parameters → LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 同步改成 3/4），代价是 RTOS 临界区（BASEPRI）的屏蔽范围扩大，P3 里「PRIMASK → BASEPRI」的收益会被削弱。
- **推荐做法**：先按 4.2 第 1 条只提高 DMA 仲裁优先级，NVIC 与 `LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY` 都保持 5；等 P1 验收确认确实还有丢字节，再单独评估这一项。

### 4.4 重生成后的复核清单

1. `git diff` 只看生成文件，确认业务代码（`APP/`、`BSP/`）没有被覆盖。
2. 逐项核对：`usart.c` 三个波特率/停止位、`dma.c` 各 NVIC 优先级、`can.c` 的 TX 中断与 TXFP、`FreeRTOSConfig.h` 的 `TOTAL_HEAP_SIZE` 与 `LIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`。
3. `freertos.c` 新增任务体仍为 `__weak`，实体在 `APP_Tasks.c`；新增 IPC 对象出现在对应的 `RTOS_*` 用户区。
4. 编译一次并确认 `-Wall` 无新增告警，再开始 P0 的代码改动。

---

## 5. 非 CubeMX 的代码改动清单（确认后才执行，此处只列职责）

| 文件 | 改动职责 | 阶段 |
|---|---|---|
| 新增 `APP/Inc/ipc.h` / `APP/Src/ipc.c` | 集中声明/创建并持有全部队列、互斥量、信号量、事件组句柄与快照类型 | P0 |
| 新增 `APP/Inc/input_task.h` / `APP/Src/input_task.c` | Input_Task：拿缓冲 → 解包 → 发布输入快照 | P1 |
| `APP/Src/APP_Tasks.c`、`APP/Inc/APP_Tasks.h` | 任务体改为「取快照 → 计算 → 发布快照」，周期常量保留 | P0~P2 |
| `BSP/Inc/bsp_usart.h` / `BSP/Src/bsp_usart.c` | ISR 只切缓冲+通知；错误回调保留；衰减系数逻辑移到 Mode 侧或保持不变 | P1 |
| `BSP/Inc/bsp_can.h` / `BSP/Src/bsp_can.c` | 临界区改 BASEPRI；可选 TX 完成通知；队列与计数保留 | P3 |
| `APP/Src/mode_manager.c`、`motor_config.c`、`motor_control.c` | 单写者、快照消费、清理反向写与矛盾注释 | P2/P4 |
| `APP/Src/monitor.c` | 栈高水位、队列高水位、心跳与可选喂狗 | P2/P3 |
| `APP/Src/communication.c` | MiniPC 解包移到 Input_Task；移除零调用发送函数 | P1/P4 |
| `Gimbal/CMakeLists.txt` | 注释与链接目标修正（非 CubeMX） | P4 |
| 新增 `Gimbal/ARCHITECTURE.md` | 样板模板：任务表 / IPC 对象表 / 数据所有权表 | P4 |

---

## 6. 待确认决策项（确认后我再动手）

1. **输入侧方案**：A 双缓冲 + 任务通知（推荐）｜ B `xStreamBuffer` 推字节流｜ C 队列直接搬原始帧。
2. 是否新增 `inputTask`；若新增，优先级取 AboveNormal(32) 还是与 Mode 同级。
3. `controlTask` 是否提到 AboveNormal（推荐是）；`imuTask` 是否保持 Realtime。
4. 堆大小取 `20480` 还是 `24576`。
5. 二值/计数信号量选哪一处落地（建议：帧到达计数用计数信号量，初始化完成用二值信号量），并确认与任务通知不重复。
6. 互斥量首个示范是否用 `Shoot_Heat_Data`。
7. 是否启用 IWDG（建议放到 P3，等心跳机制做完再开）。
8. 阶段推进方式：一次做完 P0~P2，还是每阶段单独确认一次。
9. 是否允许为跑通链路临时动 `rm-common`（**默认否**）。

---

## 7. 验收标准（全阶段完成后）

1. 编译 0 warning；`libs/rm-common/tests` 的 `make check` 仍全绿（确认未破坏公共仓契约）。
2. 连续运行 30min：`CAN_Tx_Sent_Cnt ≈ CAN_Tx_Complete_Cnt`，`Drop/Fail` 不增长，`CAN_Init_Err_Flags = 0`。
3. 2ms 控制周期抖动 < 0.2ms，且不因 1ms IMU 任务而丢周期。
4. 遥控断流 200~240ms 时，80ms 衰减与 500ms 停机行为与 `DEBUG_LOG.md` 一致；恢复后无「跑过头」。
5. 各任务栈高水位余量 > 25%；`configASSERT` / 栈溢出 Hook 不触发，且一旦触发能被观测到。
6. 冷启动 20 次、模式快速切换 100 次、遥控/图传热插拔，均无 HardFault、无角度跳变。
7. `Gimbal/ARCHITECTURE.md` 的 IPC 对象表与实际代码一致，可直接被 Manipulator 复用。

## 8. 明确不做

- 不改 `libs/rm-common` 源码、不更新 submodule 指针。
- 不动 `Custom-Controller`、`Manipulator`。
- 不手改任何 CubeMX 生成文件（所有配置回到 `.ioc`）。
- 不顺手调整 PID 参数、控制算法、力矩宏与遥控协议语义——本轮只做框架与同步模型。
