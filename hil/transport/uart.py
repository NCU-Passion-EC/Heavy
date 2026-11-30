"""串口传输实现（基于 pyserial）。

用于：
  - 注入遥控帧 / 裁判系统帧 / 视觉帧（连到板子的接收 UART）；
  - 监听板子的调试串口输出（如果有）。

用法：
  from hil.transport.uart import UartLink
  link = UartLink(port="/dev/ttyUSB0", baudrate=115200)
"""
import serial

from .base import Link


class UartLink(Link):
    name = "uart"

    def __init__(self, port: str, baudrate: int = 115200, timeout: float = 1.0):
        self.port = port
        self.baudrate = baudrate
        self._ser = serial.Serial(
            port=port,
            baudrate=baudrate,
            bytesize=serial.EIGHTBITS,
            parity=serial.PARITY_NONE,
            stopbits=serial.STOPBITS_ONE,
            timeout=timeout,
        )

    def send(self, data: bytes) -> int:
        return self._ser.write(data)

    def recv(self, timeout: float = 1.0) -> bytes:
        # 读满当前缓冲里已有的字节；若无则等 timeout 后再读一次
        self._ser.timeout = timeout
        return self._ser.read(self._ser.in_waiting or 1)

    def close(self) -> None:
        if self._ser.is_open:
            self._ser.close()
