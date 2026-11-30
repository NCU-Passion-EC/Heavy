"""CAN 传输实现（基于 python-can）。

用于监听 / 注入板间通信 CAN 总线（云台 hcan2，1Mbps）。

用法：
  from hil.transport.can_link import CanLink
  link = CanLink(channel="can0", interface="socketcan", bitrate=1000000)

说明：具体 interface / channel 取决于你的 USB-CAN 适配器。
  - 常见：socketcan（Linux 上的 can0/vcan0）、slcan、pcan、kvaser 等。
  - 见 python-can 文档 https://python-can.readthedocs.io/
"""
import time
from dataclasses import dataclass, field

from .base import Link


@dataclass
class CanFrame:
    """一帧 CAN 数据。"""
    arb_id: int
    data: bytes
    timestamp: float = field(default_factory=time.time)
    is_extended: bool = False


class CanLink(Link):
    name = "can"

    def __init__(self, channel: str = "can0", interface: str = "socketcan",
                 bitrate: int = 1000000, receive_own: bool = True):
        import can
        self._bus = can.interface.Bus(
            channel=channel, interface=interface, bitrate=bitrate,
            receive_own_messages=receive_own,
        )

    def send(self, data: bytes) -> int:
        # CAN 一次只能发一帧（<=8 字节）；上层应通过 send_frame 发
        raise NotImplementedError("CAN 请用 send_frame(arb_id, data)")

    def send_frame(self, arb_id: int, data: bytes) -> None:
        import can
        msg = can.Message(arbitration_id=arb_id, data=data, is_extended_id=False)
        self._bus.send(msg)

    def recv(self, timeout: float = 1.0) -> bytes:
        raise NotImplementedError("CAN 请用 recv_frame()")

    def recv_frame(self, timeout: float = 1.0) -> "CanFrame | None":
        import can
        msg = self._bus.recv(timeout=timeout)
        if msg is None:
            return None
        return CanFrame(
            arb_id=msg.arbitration_id,
            data=bytes(msg.data),
            timestamp=msg.timestamp,
            is_extended=msg.is_extended_id,
        )

    def close(self) -> None:
        self._bus.shutdown()
