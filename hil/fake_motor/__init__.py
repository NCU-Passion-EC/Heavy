"""fake_motor —— 软件在环的"假电机"模块（方案 B）。

在真机 HIL 中，被测板（云台 / 底盘 / 机械臂）会通过 CAN 向电机发送控制帧，
期望收到电机回传的反馈帧。本模块在 PC 端用纯 Python 实现一套电机物理模型：

- 收到 CAN 控制帧（M3508/M2006 的电流控制，DM4310 的 MIT 模式）
- 用一阶电流环 + 转矩 -> 角加速度 -> 角速度 -> 角位置 积分，模拟电机响应
- 按真实电机协议（大疆 / 达妙）组出反馈帧回传给被测板

这样被测板无需接真电机，即可跑通完整的"控制 -> 反馈 -> PID 闭环"链路。
"""

from .model import (
    M3508Model,
    M2006Model,
    DM4310Model,
    MotorModel,
)
from .feedback import (
    encode_m3508_feedback,
    encode_m2006_feedback,
    encode_dm4310_feedback,
)
from .control import (
    decode_m3508_control,
    decode_m2006_control,
    decode_dm4310_control,
)
from .bus import MotorBus
from .factory import build_gimbal_bus, build_chassis_bus, build_full_bus
from .runner import FakeMotorRunner

__all__ = [
    "M3508Model",
    "M2006Model",
    "DM4310Model",
    "MotorModel",
    "encode_m3508_feedback",
    "encode_m2006_feedback",
    "encode_dm4310_feedback",
    "decode_m3508_control",
    "decode_m2006_control",
    "decode_dm4310_control",
    "MotorBus",
    "build_gimbal_bus",
    "build_chassis_bus",
    "build_full_bus",
    "FakeMotorRunner",
]
