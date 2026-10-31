# 云台 CAN 与遥控问题排查日志

- 日期：2026-10-31
- 工程：Gimbal（STM32F407IGHx + FreeRTOS）
- 相关总线：CAN1（Pitch DM4310 + 3×M3508 摩擦轮）、CAN2（Yaw/Dial DM4310）
- 相关遥控：VT13（USART1, 921600）/ DR16（USART3, 100000, 9B, EVEN）

---

## 一、初始问题：CAN1 上“Pitch 和摩擦轮只能动一个”

### 现象

- CAN1 上 Pitch 能动时，摩擦轮不动。
- 在 DM4310 力矩帧和 M3508 电流帧之间加 `vTaskDelay(2)` 后，摩擦轮能动，但 Pitch 不动。
- 现象随发送顺序/延时变化，看起来像“CAN 总线被阻塞”。

### 根因

1. STM32F407 的 bxCAN **每个 CAN 外设只有 3 个发送邮箱**。
2. 一个控制周期内往同一路 CAN 发送的帧数可能超过 3：
   - Pitch 的 clear-error / enable（`Motor_Enable()`）
   - Pitch 力矩帧
   - 摩擦轮 0x200 电流帧
3. `HAL_CAN_AddTxMessage()` 在 3 个邮箱都忙时返回 `HAL_BUSY`；原来的 `RM_Bus_Send()` 没有检查返回值，第 4 帧被静默丢弃。
4. `vTaskDelay(2)` 只是让邮箱在延时期间腾空，把“第 4 帧”换成了另一帧（所以故障从摩擦轮换到 Pitch），并没有解决问题，而且破坏了 2 ms 控制周期。

### 解决

`BSP/Src/bsp_can.c` 改为**每路 CAN 独立软件发送队列 + 中断补帧**：

- `RM_Bus_Send()`：
  - 按 `hcan1` / `hcan2` 选择对应队列；
  - 关中断写入队列，更新 `head`；
  - 立刻调用 `BSP_CAN_Tx_Kick()` 尝试发送，不等下一次控制周期。
- `BSP_CAN_Tx_Kick_Locked()`：
  - 邮箱有空位就把队列帧填入；
  - 邮箱满就退出，等发送完成中断再补；
  - `HAL_CAN_AddTxMessage()` 失败就退出，留到下次。
- `HAL_CAN_TxMailbox0/1/2CompleteCallback()`：
  - 每个邮箱发送完成时调用 `BSP_CAN_Tx_Kick_FromISR()`，立即补下一帧。
- `BSP_CAN_Tx_Process()`：
  - 控制任务里每周期调用一次，作为中断发送的兜底；
  - 已从 `Motor_Control()` 之前挪到之后（见 `APP/Src/APP_Tasks.c`）。
- 任务侧 `BSP_CAN_Tx_Kick()` 用 `__disable_irq()/__set_PRIMASK()` 保护，避免和发送完成中断同时操作队列/HAL；中断侧天然互斥。
- 队列 `head/tail` 加 `volatile`，并在数据写入和 `head` 更新之间加 `__DMB()`。

CubeMX 需要配合的配置：

- `Connectivity → CAN1 → NVIC Settings`：使能 **CAN1 TX Interrupts**，优先级 5；
- `Connectivity → CAN2 → NVIC Settings`：使能 **CAN2 TX Interrupts**，优先级 5；
- 生成代码中确认：
  - `Core/Src/can.c` 有 `HAL_NVIC_SetPriority/EnableIRQ(CAN1_TX_IRQn, 5, 0)` 和 `CAN2_TX_IRQn`；
  - `Core/Src/stm32f4xx_it.c` 有 `CAN1_TX_IRQHandler` / `CAN2_TX_IRQHandler` 调用 `HAL_CAN_IRQHandler(&hcan1/&hcan2)`。
- `BSP_CAN_Init()` 中：
  - `HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY);`
  - `HAL_CAN_ActivateNotification(&hcan2, CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_TX_MAILBOX_EMPTY);`

其他注意：

- `CAN_MCR_TXFP` 保持使能（按请求顺序发送）；关闭后邮箱按 ID 优先级发，0x200 摩擦轮帧在 MCU 自己的帧里优先级最低，容易被 DM 帧压后。
- 不要在控制任务里用 `vTaskDelay()` 等邮箱；队列 + 中断补帧已经不需要。

最终实现的代码范围：

- `BSP/Src/bsp_can.c`：每路队列、`RM_Bus_Send`、`Kick`、发送完成回调、兜底；
- `BSP/Inc/bsp_can.h`：只保留 `BSP_CAN_Init()` / `BSP_CAN_Tx_Process()` 接口；
- `APP/Src/APP_Tasks.c`：`BSP_CAN_Tx_Process()` 放在 `Motor_Control()` 之后；
- CubeMX：CAN1/CAN2 TX 中断。

> 调试期间临时加过的发送/完成/失败/队列满计数、TEC/REC/BOFF 快照、Abort 回调已全部删除，保持精简。

---

## 二、后续问题：所有电机“一下有力一下没力”

### 现象

- 控制量已经全部置 0：
  - `Gimbal_Yaw_Torque_Control(0)`
  - `Gimbal_Pitch_Torque_Control(0)`
  - `Gimbal_Dial_Torque_Control(0)`
  - `Gimbal_Friction_Current_Control(0,0,0)`
- 现象仍然存在：所有电机同时周期性有力/没力。

### J-Link 运行态数据（关键证据）

- `Gimbal_Mode` 在 `STOP_MODE` 和 `SEPARATION_MODE` 之间来回跳；
- `Switch_Var` 随模式在“全 false”和“全 true”之间跳；
- `STOP_MODE` 时 `Remote_Update_Time` 落后 `uwTick`：
  - 210 ms
  - 241 ms
- `SEPARATION_MODE` 时 `Remote_Update_Time` 落后 `uwTick`：0 ~ 34 ms；
- `Control_Mode = REMOTE_CONTROL`；
- `switch_toggle = 0`；
- `mode_selection = 1`（RIGHT_BUTTON_PRESS，锁存）；
- 原始按键位 `left/right/pause/trigger` 均为 0。

CAN 计数：

- `Tx_Sent == Tx_Complete`；
- `TEC = REC = BOFF = 0`；
- 说明总线本身正常，电机和 CAN 硬件没有问题；
- `QueueFull` 历史计数较大，但在采样期间没有增长（和调试器暂停后控制任务补跑有关，下节说明）。

### 根因

1. 遥控链路存在 **大于 100 ms 的断流**（实测 210/241 ms）。
2. `REMOTE_TIMEOUT_TIME = 100 ms` 的断联保护在断流时把云台模式强制切成 `STOP_MODE`。
3. 遥控帧恢复后，`Remote_Control_Set()` 按锁存的 `mode_selection = RIGHT` 切回 `SEPARATION_MODE`。
4. `Switch_Var` 的电机开关跟着模式全 0/全 1；虽然 PID 输出是 0，但力矩宏里的固定阻尼仍然受开关控制：
   - Yaw：`Switch_Var.Yaw_Motor * 0.1`
   - Pitch：`Switch_Var.Pitch_Motor * 0.5`
   - Dial：`Switch_Var.Dial_Motor * 0.5`
   所以模式一跳，阻尼就在 0 和有效值之间切，表现为“一下有力一下没力”。
5. `mode_selection` 是 VT13 解析里锁存的：右键按过一次后会一直是 RIGHT。如果不想让云台处于 SEPARATION，按左键/暂停键把模式切回 STOP。

### 解决

- `BSP/Inc/bsp_usart.h`：
  - `REMOTE_TIMEOUT_TIME` 从 **100 ms** 改为 **500 ms**；
  - 实测断流 210~241 ms，100 ms 太敏感；500 ms 仍保留断联保护。
- 结果：短于 500 ms 的遥控断流不会再触发 STOP，模式不再来回切，阻尼稳定，“有力/没力”消失。

### 相关修复

- `Motor_Enable()` 改为每 100 ms 重试一次 `ClearError + Enable`：
  - 避免故障清除后没有 Enable、电机一直失能；
  - 避免 `Error == 0` 时每 2 ms 发 Enable 和 MIT 力矩帧交替。

---

## 三、遥控通道波形出现平台段

### 现象

- 操作遥控器某个通道时，理论上应该连续出现尖峰；
- 实际波形中明显有几段停在约 993.75（中位）几十~几百 ms。

### 分析

- 这些平台段和 J-Link 测到的 `Remote_Update_Time` 断流一致（210/241 ms）。
- **100 ms 不是遥控器的丢包单位**，而是代码里的断联判定阈值；
- 实际断流本身就超过 100 ms：按 100 Hz 算约 20 帧，按 DR16 14 ms 算约 15 帧；
- 所以不是“偶尔丢一帧”，而是整段链路没有数据/接收机输出中位。

### 排查建议（这部分不需要改代码）

1. 先确认当前用的是哪路遥控：
   - VT13：`USART1`，921600；
   - DR16：`USART3`，100000，9 位数据（8 数据 + 偶校验），1 停止位。
   - 两路都会更新 `Remote_Update_Time`。
2. 用逻辑分析仪/示波器看接收机输出或 MCU 的 RX 引脚：
   - 平台段线上没有数据 → 接收机/射频/图传链路问题；
   - 线上有数据但变量不动 → UART 配置、解析、DMA/IDLE 处理问题。
3. DR16：
   - 检查接收机对码、天线、供电；
   - DBUS 是反相信号，确认板上的反相电路；
   - `USART3` 参数：100000、9B、EVEN、**1 停止位**（之前是 2 停止位，已改为 1；如果 CubeMX 重新生成，确认没有被改回去）；
   - 共地、线序、屏蔽。
4. VT13：
   - 检查图传链路/遥控器对码、天线、供电；
   - 921600 波特率、线序、共地；
   - 视频链路未建立或信号弱时，图传链路可能断。
5. 调试器里看 `USART1/USART3` 的 SR 错误位（ORE/FE/PE/NE）和 DMA NDTR：
   - 判断是“线上没有数据”还是“MCU 接收提前停止”；
   - 当前 `HAL_UART_ErrorCallback()` 会重启接收，但错误的根源仍需排查。
6. 换一根线、换一个接收机、换遥控器电池/拉近距离对比，排除射频干扰。

### 当前状态

- 代码超时已放宽到 500 ms，短于 500 ms 的平台段不会再导致停机；
- 但遥控链路本身的断流仍然存在，需要按上面的步骤排查/更换。

---

## 四、CAN 发送队列最终实现（精简版）

### 数据结构

```c
#define CAN_TX_QUEUE_SIZE 16

typedef struct
{
    uint16_t std_id;
    uint8_t  data[8];
} CanTxFrame_t;

typedef struct
{
    CanTxFrame_t frame[CAN_TX_QUEUE_SIZE];
    volatile uint16_t head;
    volatile uint16_t tail;
} CanTxQueue_t;

static CanTxQueue_t CAN1_Tx_Queue;
static CanTxQueue_t CAN2_Tx_Queue;
```

### 发送流程

1. `RM_Bus_Send()`：
   - 按 `hcan` 选 `CAN1_Tx_Queue` / `CAN2_Tx_Queue`；
   - 关中断，写帧、更新 `head`；
   - 开中断后立即 `BSP_CAN_Tx_Kick()`；
   - 队列满返回 -1。
2. `BSP_CAN_Tx_Kick_Locked()`：
   - `while (tail != head)`；
   - 邮箱没有空位就 break；
   - `HAL_CAN_AddTxMessage()` 成功则 `tail++`，失败也 break。
3. 发送完成中断：
   - `HAL_CAN_TxMailbox0/1/2CompleteCallback()` → `BSP_CAN_Tx_Kick_FromISR()`。
4. 兜底：
   - `BSP_CAN_Tx_Process()` 在控制任务里 Kick 两路，已放在 `Motor_Control()` 之后。

### 精简说明

- 已删除：发送/完成/失败/队列满计数、TEC/REC/BOFF 快照、Abort 回调；
- 只保留：每路队列、入队立即发、发送完成中断补帧、控制任务兜底；
- 任务侧用 `__disable_irq()` 保护，中断侧不需要再关中断；
- `head/tail` 使用 `volatile`，帧数据写入后 `__DMB()` 再更新 `head`。

---

## 五、遥控断流期间的“跑过头”：两级超时

### 现象

- 用户反馈操作遥控时有“一点点卡顿感”；
- 链路真实存在 200~240 ms 空窗（第三节已测到）。

### 根因

单纯把 `REMOTE_TIMEOUT_TIME` 放宽到 500 ms，只解决了“断流时切 STOP”，没解决断流**期间**的行为：

- `Motor_Target_Update()` 每 2 ms 把 `std_ch0*0.001f*6.28f`、`mouse.x/2500`、`mouse.z/100` 增量累加一次；
- 断流时 `Remote_Pack` 冻结在最后一帧，控制任务仍按这个值继续累加；
- 结果：200 ms 断流 ≈ 100 个周期持续加速，链路恢复后突然回到真实摇杆量 → “跑过头再顿一下”。

### 解决

在 `BSP/Src/bsp_usart.c` 增加输入衰减系数，形成两级判定：

| 门限 | 行为 |
|---|---|
| `< 80 ms` | 系数 1.0，正常操作无感 |
| `≥ 80 ms` | 每 2 ms 衰减 0.05，约 40 ms 归零，云台/摩擦轮平滑停住 |
| `≥ 500 ms` | 仍按原逻辑强制 `STOP_MODE` |

- `REMOTE_INPUT_HOLD_MS = 80`（VT13 33 ms / DR16 14 ms 的 2.5 帧，不误触发）；
- `REMOTE_INPUT_DECAY_STEP = 0.05f`；
- 只作用于连续量（摇杆、鼠标 xy/z），按键与 `mode_selection` 不参与，模式不会被误切；
- 调用点在 `APP_Tasks.c` 的 `Mode_Task`，必须在 `Motor_Config_Update()` 之前。

### 注意

- 这是**软件兜底**，200 ms 断流本身仍需按第三节排查（图传、接收机、天线、供电）；
- DR16 分支已补长度校验（`Size == DR16_RX_LEN` 才解码），并把长度异常帧数记到 `Remote_Rx_Err_Cnt`，正常应保持为 0；
- VT13 分支仍未改（缓冲区 21 字节、长度传常量、无拼接），原因与触发条件见下。

### 为什么 VT13 暂时不改

- `VT13_Conversion()` 的单测 `test_image_link` 会喂 39 字节的 `0xA5` 帧（cmd `0x0302`），说明设计上认为图传链路会带 `0xA5` 帧；
- 但实机 `VT13_Buffer[21]` 只有 21 字节，39 字节的帧到第 21 字节就触发 DMA TC，后 18 字节直接丢，下一个 0xA9 帧还会因为错位解析失败；
- **触发条件**：图传链路里是否真的有 `0xA5` 帧。只有接了裁判系统转发或自定义控制器时才成立；
- 判据：逻辑分析仪抓 USART1_RX，看有没有 `A5` 帧头；或在回调里加一行统计 `VT13_Buffer[0] == 0xA5` 的次数；
- 一旦确认存在 `0xA5` 帧，就必须改（缓冲 ≥128、长度传 `Size`、加残帧拼接、`rxdata_len` 改 `uint16_t`），否则遥控帧会被周期性顶掉。

---

## 六、结论

| 阶段 | 现象 | 根因 | 解决 |
|---|---|---|---|
| 1 | CAN1 上 Pitch/摩擦轮只能动一个 | 3 个发送邮箱，超过 3 帧时第 4 帧 HAL_BUSY 被丢 | 每路 CAN 软件队列 + 发送完成中断补帧 + 兜底 |
| 2 | 所有电机一下有力一下没力 | 遥控断流 >100 ms，超时切 STOP；恢复后按锁存 RIGHT 切回 SEPARATION，阻尼跟着 Switch_Var 切 | 超时 100 ms → 500 ms |
| 3 | 遥控通道波形有平台段 | 遥控链路/接收机真实断流 200+ ms；100 ms 只是代码阈值 | 不改代码，按第三节排查链路 |
| 4 | 操作遥控有“跑过头再顿一下” | 断流期间遥控量冻结但仍在累加，云台按最后一帧速度继续跑 | 两级超时：80 ms 起衰减、40 ms 归零，500 ms 仍停机 |

### 遗留

- 遥控链路的断流仍需排查/更换；500 ms 只是软件兜底。
- 如果正常运行时 CAN 队列满计数还在增长（不接调试器暂停），说明控制任务被 IMU 任务/CPU 拖住：
  - 优先使用优化构建（RelWithDebInfo / `-O2 -g`）而不是 Debug `-O0`；
  - 必要时调整 IMU/Control 任务优先级，或减少 1 kHz IMU 任务的工作量。
