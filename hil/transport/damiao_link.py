"""达妙 USB-CAN 传输实现（串口桥协议）。

达妙 USB-CAN（VID:PID 2e88:4603）走串口桥协议，不是标准 socketcan。
本实现用 pyserial 直接收发达妙 16/30 字节帧，对外暴露与 CanLink 完全一致的
接口（send_frame / recv_frame / close），因此 FakeMotorRunner、CanSniffer
等上层代码无需改动即可使用。

用法：
    from hil.transport.damiao_link import DamiaoCanLink
    link = DamiaoCanLink(port="/dev/ttyACM0", bitrate=1000000)

说明：
  - 串口默认波特率 921600（达妙串口桥）。
  - CAN bitrate 通过达妙设置帧配置（1Mbps 等）。
"""

from __future__ import annotations

import time
from dataclasses import dataclass, field

from .damiao_protocol import (
    build_send_frame,
    build_set_bitrate_frame,
    parse_frames,
    parse_recv_frame,
    DEFAULT_SERIAL_BAUD,
    DamiaoCanFrame,
)


@dataclass
class CanFrame:
    """一帧 CAN 数据（与 can_link.CanFrame 同构）。"""
    arb_id: int
    data: bytes
    timestamp: float = field(default_factory=time.time)
    is_extended: bool = False


class DamiaoCanLink:
    """达妙 USB-CAN 的 CAN 通道（串口桥协议）。"""

    name = "damiao"

    def __init__(self, port: str = "/dev/ttyACM0", bitrate: int = 1000000,
                 baudrate: int = DEFAULT_SERIAL_BAUD):
        import serial
        self._ser = serial.Serial(port, baudrate=baudrate, timeout=0.1)
        self._buf = bytearray()
        # 配置 CAN 波特率
        self._ser.write(build_set_bitrate_frame(bitrate))
        time.sleep(0.2)

    def send_frame(self, arb_id: int, data: bytes,
                   is_extended: bool = False, is_remote: bool = False) -> None:
        frame = build_send_frame(arb_id, data, is_extended, is_remote)
        self._ser.write(frame)

    def send(self, data: bytes) -> int:
        raise NotImplementedError("达妙 CAN 请用 send_frame(arb_id, data)")

    def recv(self, timeout: float = 1.0) -> bytes:
        raise NotImplementedError("达妙 CAN 请用 recv_frame()")

    def recv_frame(self, timeout: float = 1.0) -> "CanFrame | None":
        import serial
        self._ser.timeout = timeout
        try:
            chunk = self._ser.read(64)
        except (serial.SerialException, OSError):
            # 设备断开：pyserial 抛 SerialException，USB 直接拔线则可能抛
            # OSError（Input/output error）。两者都应视为「链路断开」，返回
            # None 让上层 runner 优雅降级，而不是让采集线程崩溃。
            return None
        if chunk:
            self._buf.extend(chunk)
        frames, self._buf = parse_frames(self._buf)
        for f in frames:
            parsed = parse_recv_frame(f)
            if parsed is not None:
                return CanFrame(
                    arb_id=parsed.arb_id,
                    data=parsed.data,
                    timestamp=time.time(),
                    is_extended=parsed.is_extended,
                )
        return None

    def close(self) -> None:
        try:
            self._ser.close()
        except Exception:
            pass
