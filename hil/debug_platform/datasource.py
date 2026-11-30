"""数据源聚合：后台读串口 + CAN，解析成信号，推入 SignalBuffer。

这是调试平台的"数据引擎"：
  - 串口：MiniPC 帧（pitch/yaw/mode）—— 云台 uart6
  - CAN：板间广播（0x110 遥控、0x130 裁判、0x150 版本等）—— 按配置解析

用法：
    from hil.debug_platform.datasource import DataSource
    src = DataSource(buf, uart_port=..., can_channel=...)
    src.start()   # 后台线程开始采集
    ...
    src.stop()
"""
import threading
import time

from .signals import SignalBuffer
from .minipc_parser import MiniPcParser
from ..protocol.config import load_config
from ..protocol.frame_parser import FrameParser


class DataSource:
    def __init__(self, buf: SignalBuffer,
                 uart_port: str = None,
                 can_channel: str = None,
                 can_interface: str = "socketcan"):
        self._buf = buf
        self._uart_port = uart_port
        self._can_channel = can_channel
        self._can_interface = can_interface
        self._running = False
        self._threads = []

        self._parser = MiniPcParser()
        self._cfg = load_config()
        self._frame_parser = FrameParser(self._cfg)

        self._uart = None
        self._can = None

        # CAN 帧历史（最近 N 帧，供前端列表展示）
        self._can_frames = []
        self._can_frames_lock = threading.Lock()

    def start(self) -> None:
        if self._running:
            return
        self._running = True

        # 串口数据源
        if self._uart_port:
            from ..transport import UartLink
            self._uart = UartLink(port=self._uart_port, baudrate=115200)
            threading.Thread(target=self._uart_loop, daemon=True).start()

        # CAN 数据源
        if self._can_channel:
            from ..transport import CanLink
            self._can = CanLink(channel=self._can_channel,
                                interface=self._can_interface, bitrate=1000000)
            threading.Thread(target=self._can_loop, daemon=True).start()

    def _uart_loop(self):
        while self._running:
            try:
                data = self._uart.recv(timeout=0.2)
                if data:
                    for sig in self._parser.feed(data):
                        if sig:
                            for k, v in sig.items():
                                self._buf.push(f"imu.{k}", v)
            except Exception:  # noqa: BLE001
                time.sleep(0.2)

    def _can_loop(self):
        while self._running:
            try:
                frame = self._can.recv_frame(timeout=0.2)
                if frame is None:
                    continue
                parsed = self._frame_parser.parse(frame.arb_id, frame.data)
                if parsed:
                    prefix = f"can.0x{frame.arb_id:X}"
                    for k, v in parsed.items():
                        self._buf.push(f"{prefix}.{k}", v)
                # 记录帧历史
                with self._can_frames_lock:
                    self._can_frames.append({
                        "id": frame.arb_id,
                        "hex": frame.data.hex(" "),
                        "parsed": parsed,
                    })
                    if len(self._can_frames) > 50:
                        self._can_frames = self._can_frames[-50:]
            except Exception:  # noqa: BLE001
                time.sleep(0.2)

    def recent_can_frames(self) -> list:
        """最近 CAN 帧列表（供前端）。"""
        with self._can_frames_lock:
            return list(self._can_frames)

    def stop(self):
        self._running = False
        for t in self._threads:
            t.join(timeout=1.0)
        if self._uart is not None:
            try:
                self._uart.close()
            except Exception:  # noqa: BLE001
                pass
        if self._can is not None:
            try:
                self._can.close()
            except Exception:  # noqa: BLE001
                pass
