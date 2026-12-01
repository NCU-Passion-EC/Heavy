"""HIL 注入器：把协议帧发到真实板子。

- 遥控帧注入：走 VT13 图传串口（云台 huart1，PB7=RX/PA9=TX，921600 8N1）
- 后续可扩展裁判系统帧、视觉帧

用法：
    from hil.inject.remote_injector import RemoteInjector
    inj = RemoteInjector(uart_link)
    inj.send_mode(switch_toggle=2)   # 注入"切到某档"的遥控帧
"""
import time

from ..protocol.remote_frame import build_remote_frame


class RemoteInjector:
    """向真实板子注入 VT13 遥控帧。"""

    def __init__(self, uart_link):
        self._link = uart_link
        self._period = 0.01  # 默认 10ms 一帧，模拟真实遥控器 100Hz

    def send_raw(self, frame: bytes) -> int:
        return self._link.send(frame)

    def send(self, **kwargs) -> int:
        """组一帧并发送，kwargs 见 build_remote_frame。"""
        frame = build_remote_frame(**kwargs)
        return self._link.send(frame)

    def hold(self, seconds: float, **kwargs) -> None:
        """以固定周期持续发送同一帧 seconds 秒（模拟按住不放）。"""
        deadline = time.time() + seconds
        while time.time() < deadline:
            self.send(**kwargs)
            time.sleep(self._period)

    def send_mode(self, switch_toggle: int) -> int:
        """发送"把 CNS 开关拨到某档"的遥控帧，其余通道保持中值。"""
        return self.send(switch_toggle=switch_toggle)
