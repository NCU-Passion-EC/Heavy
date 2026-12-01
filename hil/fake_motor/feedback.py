"""反馈帧编码 —— 把电机模型状态组回真实电机反馈帧。

严格对齐固件解包逻辑：
- M3508 / M2006（大疆协议）：8 字节反馈帧，大端：
    [0:2]=机械角度(0~8191)  [2:4]=转速(rpm, int16)  [4:6]=实际电流(int16)
    [6]=温度(°C)  [7]=保留
- DM4310（达妙协议）：8 字节反馈帧：
    [0] 高4位=故障码(0x0=正常)，低4位=MasterID
    [1:3]=位置(16bit)  [3:5]=速度(12bit)  [4:6]=转矩(12bit)
    [6]=MOS温度  [7]=线圈温度
"""

from __future__ import annotations

import math
from typing import List

from .model import MotorModel


def _clamp_int16(v: float) -> int:
    v = max(-32768, min(32767, round(v)))
    return v


def encode_m3508_feedback(model: MotorModel, master_id: int) -> bytes:
    """大疆 M3508/M2006 反馈帧。master_id 是反馈帧 ID 的低 8 位（0x201~0x208 之类）。

    电流映射严格对齐固件 M3508_CURRENT_MAPPING = 20.0/16384.0（A/bit），
    即 raw = current_A * 16384 / 20。M2006 用 M2006_CURRENT_MAPPING = 10.0/10000.0，
    这里由 encode_m2006_feedback 单独处理。
    """
    angle = int(model.encoder_angle()) & 0xFFFF
    speed = _clamp_int16(model.speed_rpm) & 0xFFFF
    current_raw = _clamp_int16(model.i_act * (16384.0 / 20.0)) & 0xFFFF
    temp = int(max(0, min(255, model.temperature))) & 0xFF
    return bytes([
        (angle >> 8) & 0xFF, angle & 0xFF,
        (speed >> 8) & 0xFF, speed & 0xFF,
        (current_raw >> 8) & 0xFF, current_raw & 0xFF,
        temp, 0x00,
    ])


def encode_m2006_feedback(model: MotorModel, master_id: int) -> bytes:
    """M2006 反馈帧。电流映射对齐 M2006_CURRENT_MAPPING = 10.0/10000.0。"""
    angle = int(model.encoder_angle()) & 0xFFFF
    speed = _clamp_int16(model.speed_rpm) & 0xFFFF
    current_raw = _clamp_int16(model.i_act * (10000.0 / 10.0)) & 0xFFFF
    temp = int(max(0, min(255, model.temperature))) & 0xFF
    return bytes([
        (angle >> 8) & 0xFF, angle & 0xFF,
        (speed >> 8) & 0xFF, speed & 0xFF,
        (current_raw >> 8) & 0xFF, current_raw & 0xFF,
        temp, 0x00,
    ])


def encode_dm4310_feedback(model: MotorModel, master_id: int, error: int = 0) -> bytes:
    """达妙 DM4310 反馈帧。error 为故障码，0 表示正常。"""
    pos = model.encoder_angle()  # -pi ~ pi
    vel = model.w
    tor = model.torque

    pos_tmp = _float_to_uint_clamp(pos, -math.pi, math.pi, 16)
    vel_tmp = _float_to_uint_clamp(vel, -30.0, 30.0, 12)
    tor_tmp = _float_to_uint_clamp(tor, -10.0, 10.0, 12)

    # 位打包（对齐 DM4310.c 的 DM4310_Conversion 逆向）
    data = bytearray(8)
    data[0] = ((error & 0x0F) << 4) | (master_id & 0x0F)
    data[1] = (pos_tmp >> 8) & 0xFF
    data[2] = pos_tmp & 0xFF
    data[3] = (vel_tmp >> 4) & 0xFF
    data[4] = ((vel_tmp & 0x0F) << 4) | ((tor_tmp >> 8) & 0x0F)
    data[5] = tor_tmp & 0xFF
    data[6] = int(max(0, min(255, model.temperature))) & 0xFF
    data[7] = int(max(0, min(255, model.temperature))) & 0xFF
    return bytes(data)


def _float_to_uint_clamp(x: float, x_min: float, x_max: float, bits: int) -> int:
    span = x_max - x_min
    v = int(round((x - x_min) * ((1 << bits) - 1) / span))
    return max(0, min((1 << bits) - 1, v))
