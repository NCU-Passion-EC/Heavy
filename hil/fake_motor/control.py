"""控制帧解码 —— 把被测板发来的 CAN 控制帧还原成物理量。

严格对齐固件实现：
- M3508 / M2006：`*_Current_Control` 把 4 个 int16 电流按大端写进 8 字节，
  每 2 字节一台电机（[0:2]=电机1, [2:4]=电机2, [4:6]=电机3, [6:8]=电机4）。
  映射：M3508 20A/16384，M2006 10A/10000。
- DM4310：MIT 模式 8 字节位打包（pos 16bit, vel 12bit, kp 12bit, kd 12bit, tor 12bit），
  具体位域见 DM4310.c 的 DM4310_MIT_Control。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List


# —— 通用位映射工具（与固件 float_to_uint / uint_to_float 一致） ——
def _float_to_uint(x: float, x_min: float, x_max: float, bits: int) -> int:
    span = x_max - x_min
    v = int(round((x - x_min) * ((1 << bits) - 1) / span))
    return max(0, min((1 << bits) - 1, v))


def _uint_to_float(x: int, x_min: float, x_max: float, bits: int) -> float:
    span = x_max - x_min
    return x * span / ((1 << bits) - 1) + x_min


@dataclass
class CurrentControl:
    """M3508 / M2006 电流控制帧的解码结果。"""

    currents: List[float]  # 4 个电流，单位 A（未接的电机为 0）


def _decode_current_group(data: bytes, i_map: float) -> List[float]:
    """8 字节 -> 4 个电流（A）。"""
    out = []
    for i in range(4):
        raw = (data[2 * i] << 8) | data[2 * i + 1]
        # int16 符号
        if raw & 0x8000:
            raw -= 0x10000
        out.append(raw * i_map)
    return out


def decode_m3508_control(data: bytes) -> CurrentControl:
    """M3508：20.0 A / 16384 bit。"""
    return CurrentControl(currents=_decode_current_group(data, 20.0 / 16384.0))


def decode_m2006_control(data: bytes) -> CurrentControl:
    """M2006：10.0 A / 10000 bit。"""
    return CurrentControl(currents=_decode_current_group(data, 10.0 / 10000.0))


# —— DM4310 MIT 模式位域常量（对齐 DM4310.c） ——
_P_MIN, _P_MAX = -math.pi, math.pi
_V_MIN, _V_MAX = -30.0, 30.0
_KP_MIN, _KP_MAX = 0.0, 500.0
_KD_MIN, _KD_MAX = 0.0, 5.0
_T_MIN, _T_MAX = -10.0, 10.0


@dataclass
class MitControl:
    """DM4310 MIT 模式控制帧解码结果。"""

    pos: float
    vel: float
    kp: float
    kd: float
    tor: float
    is_command: bool = False  # 是否为命令帧（使能/失能/设零/清错）


def decode_dm4310_control(data: bytes) -> MitControl:
    """解码 DM4310 MIT 控制帧（8 字节）。"""
    # 命令帧：buf[0..6]=0xFF 且 buf[7] 为 FC/FD/FE/FB
    if data[0:7] == b"\xff\xff\xff\xff\xff\xff\xff" and data[7] in (0xFC, 0xFD, 0xFE, 0xFB):
        return MitControl(0.0, 0.0, 0.0, 0.0, 0.0, is_command=True)

    pos_tmp = (data[0] << 8) | data[1]
    vel_tmp = (data[2] << 4) | (data[3] >> 4)
    kp_tmp = ((data[3] & 0x0F) << 8) | data[4]
    kd_tmp = (data[5] << 4) | (data[6] >> 4)
    tor_tmp = ((data[6] & 0x0F) << 8) | data[7]

    pos = _uint_to_float(pos_tmp, _P_MIN, _P_MAX, 16)
    vel = _uint_to_float(vel_tmp, _V_MIN, _V_MAX, 12)
    kp = _uint_to_float(kp_tmp, _KP_MIN, _KP_MAX, 12)
    kd = _uint_to_float(kd_tmp, _KD_MIN, _KD_MAX, 12)
    tor = _uint_to_float(tor_tmp, _T_MIN, _T_MAX, 12)
    return MitControl(pos, vel, kp, kd, tor)
