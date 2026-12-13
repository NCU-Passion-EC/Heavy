"""按 Heavy 固件实际拓扑构建 MotorBus。

拓扑来源（固件 motor_config.h / motor_control.h）：

云台 Gimbal：
  - yaw    : DM4310, 控制 0x003 (CAN2), 反馈 master 0x013
  - pitch  : DM4310, 控制 0x005 (CAN1), 反馈 master 0x015
  - dial   : DM4310, 控制 0x002 (CAN2), 反馈 master 0x006
  - 摩擦一级: M3508 x3, 控制 0x200 (CAN1)，槽位 L1=1 / M1=2 / R1=3，
              反馈 master 0x202 / 0x203 / 0x204
  - 摩擦二级: M3508 x3, 控制 0x1FF (CAN1)，槽位 L2=1 / M2=2 / R2=3，
              反馈 master 0x206 / 0x207 / 0x208
  - 取头    : M2006 x2, 控制 0x200 (CAN2)，槽位 导轨=0 / 夹爪=1，
              反馈 master 0x201 / 0x202

底盘 Chassis：
  - 麦轮 LF/RF/RR/LR : M3508 x4, 控制 0x200 (CAN1)，槽位 0~3，
              反馈 master 0x201 / 0x202 / 0x203 / 0x204
  - 升降 L/R : DM4310, 控制 0x00A / 0x00B, 反馈 master 0x06A / 0x06B
"""

from __future__ import annotations

from .bus import MotorBus


def build_gimbal_bus() -> MotorBus:
    """构建云台的假电机总线。"""
    bus = MotorBus()
    # yaw / pitch / dial（DM4310）
    bus.add_dm4310(0x003, 0x013, "gimbal_yaw")
    bus.add_dm4310(0x005, 0x015, "gimbal_pitch")
    bus.add_dm4310(0x002, 0x006, "gimbal_dial")
    # 摩擦轮一级（M3508 x3，槽位 1/2/3）
    bus.add_m3508(0x200, 0x202, 1, "friction_l1")
    bus.add_m3508(0x200, 0x203, 2, "friction_m1")
    bus.add_m3508(0x200, 0x204, 3, "friction_r1")
    # 摩擦轮二级（M3508 x3，槽位 1/2/3）
    bus.add_m3508(0x1FF, 0x206, 1, "friction_l2")
    bus.add_m3508(0x1FF, 0x207, 2, "friction_m2")
    bus.add_m3508(0x1FF, 0x208, 3, "friction_r2")
    # 取头（M2006 x2，槽位 0/1）
    bus.add_m2006(0x200, 0x201, 0, "track")
    bus.add_m2006(0x200, 0x202, 1, "clamp")
    return bus


def build_chassis_bus() -> MotorBus:
    """构建底盘的假电机总线。"""
    bus = MotorBus()
    # 麦轮 LF/RF/RR/LR（M3508 x4，槽位 0~3）
    bus.add_m3508(0x200, 0x201, 0, "wheel_lf")
    bus.add_m3508(0x200, 0x202, 1, "wheel_rf")
    bus.add_m3508(0x200, 0x203, 2, "wheel_rr")
    bus.add_m3508(0x200, 0x204, 3, "wheel_lr")
    # 升降（DM4310 x2）
    bus.add_dm4310(0x00A, 0x06A, "rise_l")
    bus.add_dm4310(0x00B, 0x06B, "rise_r")
    return bus


def build_full_bus() -> MotorBus:
    """云台 + 底盘合并总线（用于整机 HIL，注意 CAN 总线需分通道，这里仅逻辑合并）。"""
    bus = build_gimbal_bus()
    chassis = build_chassis_bus()
    for spec, model in chassis.models():
        # 复用 _register 逻辑：直接调用 add_* 会因为 master_id 冲突而覆盖
        bus._register(spec, model)
    return bus
