"""达妙 USB-CAN 串口桥协议编解码。

达妙（DAMIAO）USB-CAN 适配器（华大 HDSC 芯片，VID:PID = 2e88:4603）不是
标准 socketcan/slcan 设备，而是在 USB 串口上跑一套专属 16/30 字节帧协议。

本模块实现这套协议的组帧/解帧，供 DamiaoCanLink 使用。

协议（对照达妙 python-can-damiao 逆向实现）：

发送帧（主机 -> 适配器，30 字节，用于把一帧 CAN 发到总线上）：
  [0:2]   0x55 0xAA        帧头
  [2]     0x1E             长度（30）
  [3]     0x03             命令（非反馈 CAN 转发）
  [4:8]   uint32 LE        发送次数（1）
  [8:12]  uint32 LE        发送间隔（单位 100us，10 = 1ms）
  [12]    id_type          0=标准帧(11bit) 1=扩展帧(29bit)
  [13:17] uint32 LE        CAN ID
  [17]    frame_type       0=数据帧 1=远程帧
  [18]    data_len         数据长度 0~8
  [19]    id_acc           0
  [20]    data_acc         0
  [21:29] 8 字节数据       （不足 8 字节前面补 0）
  [29]    CRC8（多项式 0x8C 反射，初值 0x00）

接收帧（适配器 -> 主机，16 字节，经实机抓包确认）：
  [0]     0xAA             帧头
  [1]     命令            0x11=接收成功 0x12=发送成功
  [2]     info            bit0~5=数据长度, bit6=扩展帧, bit7=远程帧
  [3:7]   uint32 LE       CAN ID（小端，实机确认）
  [7:15]  8 字节数据
  [15]    0x55             帧尾

设置波特率帧（5 字节）：
  0x55 0x05 <index> 0xAA 0x55
  其中 index 对应 CAN bitrate（1Mbps=0, 500k=3, 250k=5, 125k=7 ...）
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import List, Optional, Tuple

# CAN 波特率索引表（与达妙适配器一致）
BAUDRATE_INDEX = {
    1000000: 0,
    800000: 1,
    666000: 2,
    500000: 3,
    400000: 4,
    250000: 5,
    200000: 6,
    125000: 7,
    100000: 8,
    80000: 9,
    50000: 10,
    40000: 11,
    20000: 12,
    10000: 13,
    5000: 14,
}

# 默认串口波特率（达妙串口桥用 921600）
DEFAULT_SERIAL_BAUD = 921600


def crc8(data: bytes) -> int:
    """CRC8，多项式 0x8C（反射 0x31），初值 0x00。"""
    crc = 0
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x01:
                crc = (crc >> 1) ^ 0x8C
            else:
                crc >>= 1
    return crc & 0xFF


@dataclass
class DamiaoCanFrame:
    """达妙 CAN 帧（内部表示）。"""
    arb_id: int
    data: bytes
    is_extended: bool = False
    is_remote: bool = False


def build_send_frame(arb_id: int, data: bytes, is_extended: bool = False,
                     is_remote: bool = False) -> bytes:
    """构造 30 字节发送帧，把一帧 CAN 发到总线上。"""
    data = bytes(data)
    if len(data) > 8:
        raise ValueError(f"CAN 数据最多 8 字节，got {len(data)}")
    data_len = len(data)
    # 不足 8 字节前面补 0
    padded = b"\x00" * (8 - data_len) + data

    frame = bytearray()
    frame.extend(b"\x55\xAA")           # 帧头
    frame.append(0x1E)                   # 长度 30
    frame.append(0x03)                   # 命令：非反馈 CAN 转发
    frame.extend(struct.pack("<I", 1))   # 发送次数
    frame.extend(struct.pack("<I", 10))  # 发送间隔 100us*10 = 1ms
    frame.append(1 if is_extended else 0)
    frame.extend(struct.pack("<I", arb_id & 0x1FFFFFFF))
    frame.append(1 if is_remote else 0)
    frame.append(data_len)
    frame.append(0)                      # id_acc
    frame.append(0)                      # data_acc
    frame.extend(padded)
    frame.append(0)                      # CRC 占位
    frame[-1] = crc8(bytes(frame))
    return bytes(frame)


def build_set_bitrate_frame(bitrate: int) -> bytes:
    """构造 5 字节设置波特率帧。"""
    if bitrate not in BAUDRATE_INDEX:
        raise ValueError(f"不支持的 CAN 波特率：{bitrate}")
    idx = BAUDRATE_INDEX[bitrate]
    return bytes([0x55, 0x05, idx, 0xAA, 0x55])


def parse_frames(buffer: bytearray) -> Tuple[List[bytes], bytearray]:
    """从字节流中提取完整的 16 字节接收帧，返回 (完整帧列表, 剩余字节)。"""
    frames: List[bytes] = []
    i = 0
    n = len(buffer)
    remainder_pos = 0
    while i <= n - 16:
        if buffer[i] == 0xAA and buffer[i + 15] == 0x55:
            frames.append(bytes(buffer[i:i + 16]))
            i += 16
            remainder_pos = i
        else:
            i += 1
    return frames, bytearray(buffer[remainder_pos:])


def parse_recv_frame(frame: bytes) -> Optional[DamiaoCanFrame]:
    """解析一帧 16 字节接收帧，返回 DamiaoCanFrame；非接收数据帧返回 None。

    真实帧格式（经实机抓包确认）：
      aa 11 08 <CAN ID 小端 4 字节> <数据 8 字节> 55
    """
    if len(frame) != 16:
        return None
    cmd = frame[1]
    if cmd != 0x11:  # 只关心"接收成功"帧
        return None
    info = frame[2]
    # CAN ID 是小端（实机确认）
    can_id = struct.unpack("<I", frame[3:7])[0]
    data = frame[7:15]

    if info != 0:
        dlc = info & 0x3F
        is_extended = bool((info >> 6) & 0x1)
        is_remote = bool((info >> 7) & 0x1)
    else:
        is_extended = can_id > 0x7FF
        is_remote = False
        dlc = 8

    return DamiaoCanFrame(
        arb_id=can_id,
        data=data[:dlc],
        is_extended=is_extended,
        is_remote=is_remote,
    )
