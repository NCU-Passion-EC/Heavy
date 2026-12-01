# fake_motor —— 假电机模块（方案 B）

纯 Python 实现的"软件在环假电机"。被测板通过 CAN 向电机发控制帧，假电机在
PC 端做电机物理建模，再按真实电机协议组出反馈帧回传，从而在没有真电机的情况下
跑通"控制 → 反馈 → PID 闭环"整条链路。

## 为什么需要它

路线 A（真板 + Python 上位机）里，被测板（云台/底盘）要真正闭环，就必须收到电机
反馈。真电机又贵又危险（摩擦轮高速、麦轮堵转），所以用假电机替换真电机：

- 成本低、可重复、无安全风险；
- 可注入故障（堵转、过温、掉线）验证被测板保护逻辑；
- 与真机 HIL 共用同一套 CAN 收发框架。

## 模块结构

```
hil/fake_motor/
├── __init__.py      对外导出
├── model.py         电机物理模型（一阶电流环 + 刚体转子，3 类电机参数表）
├── control.py       控制帧解码（M3508/M2006 电流、DM4310 MIT）
├── feedback.py      反馈帧编码（大疆协议、达妙协议）
├── bus.py           MotorBus：CAN ID 路由 + 步进 + 组反馈帧
├── factory.py       按 Heavy 固件拓扑构建云台/底盘总线
├── selftest.py      离线自测（纯 Python，无硬件依赖）
└── demo.py          闭环演示（PC 上 PID 直接控假电机）
```

## 协议对齐说明

### M3508 / M2006（大疆协议）

- **控制帧**：8 字节，4 个 `int16` 电流大端排列，`[0:2]=电机1 ... [6:8]=电机4`。
  - M3508 电流映射 `20.0 A / 16384 bit`（`M3508_CURRENT_MAPPING`）；
  - M2006 电流映射 `10.0 A / 10000 bit`（`M2006_CURRENT_MAPPING`）。
- **反馈帧**：8 字节，`[0:2]=机械角(0~8191)` `[2:4]=转速(rpm)` `[4:6]=实际电流` `[6]=温度`。
- **反馈帧 CAN ID = MasterID 本身**（固件 `bsp_can.c` 直接 `switch(StdId)` 匹配
  MasterID，不是 `控制组基址 + MasterID`）。

### DM4310（达妙协议）

- **控制帧**：MIT 模式 8 字节位打包：pos 16bit、vel 12bit、kp 12bit、kd 12bit、tor 12bit。
  另有命令帧（使能/失能/设零/清错，`buf[0..6]=0xFF` + `buf[7]`）。
- **反馈帧**：`[0]` 高4位故障码 + 低4位 MasterID，`[1:3]=位置` `[3:5]=速度` `[4:6]=转矩`
  `[6]=MOS温度` `[7]=线圈温度`。
- **反馈帧 CAN ID = MasterID 低 8 位**（固件里 `YAW_MOTOR_MASTERID=0x013` 直接匹配）。

## Heavy 电机拓扑（与固件 motor_config.h 一致）

| 板 | 电机 | 类型 | 控制帧 ID | 反馈 MasterID |
|---|---|---|---|---|
| 云台 | yaw | DM4310 | 0x003 (CAN2) | 0x013 |
| 云台 | pitch | DM4310 | 0x005 (CAN1) | 0x015 |
| 云台 | dial（拨盘） | DM4310 | 0x002 (CAN2) | 0x006 |
| 云台 | 摩擦一级 ×3 | M3508 | 0x200 (CAN1) | 0x202/0x203/0x204 |
| 云台 | 摩擦二级 ×3 | M3508 | 0x1FF (CAN1) | 0x206/0x207/0x208 |
| 云台 | 导轨/夹爪 | M2006 ×2 | 0x200 (CAN2) | 0x201/0x202 |
| 底盘 | 麦轮 LF/RF/RR/LR | M3508 ×4 | 0x200 (CAN1) | 0x201~0x204 |
| 底盘 | 升降 L/R | DM4310 | 0x00A/0x00B | 0x06A/0x06B |

## 用法

```bash
# 离线自测（验证协议编解码 + 物理模型 + 路由）
python3 -m hil.fake_motor.selftest

# 闭环演示（PC 上 PID 直接控假电机，验证速度/位置闭环收敛）
python3 -m hil.fake_motor.demo

# 在代码里使用
from hil.fake_motor.factory import build_gimbal_bus
bus = build_gimbal_bus()
feedbacks = bus.on_control_frame(0x200, control_bytes)  # -> [(反馈ID, 8字节反馈)]
```

## 物理模型假设

- 电流环一阶滞后：`i_act += (i_ref - i_act) * (1 - exp(-dt/tau_i))`；
- 转矩 `= i_act × kt`；
- 转子 `J·dw/dt = torque - b·w - sign(w)·T_friction`，并做转速限幅（模拟反电动势上限）；
- 位置 `= ∫w dt`；编码器按电机类型折算（大疆 8192 码值 / 达妙 rad）；
- 温度随 `|i_act|` 发热缓慢上升、空载回稳。

这些假设足够让 PID 闭环收敛，但不追求高保真（不是目的，目的是可闭环、可注入故障）。
