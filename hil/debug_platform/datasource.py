"""Collect decoded telemetry and a bounded journal of received CAN frames."""
import sys
import threading
import time
from collections import deque
from importlib import import_module

from .minipc_parser import MiniPcParser
from ..protocol.config import load_config
from ..protocol.frame_parser import FrameParser


class DataSource:
    def __init__(self, buf, uart_port=None, can_channel=None, can_interface="socketcan"):
        self._buf = buf
        self._uart_port = uart_port
        self._can_channel = can_channel
        self._can_interface = can_interface
        self._stop = threading.Event()
        self._links = []
        self._threads = []
        self._lock = threading.Lock()
        self._inputs = {}
        self._can_frames = deque(maxlen=500)
        self._parser = MiniPcParser()
        self._frame_parser = FrameParser(load_config())

    def start(self):
        if self._threads or self._inputs:
            return
        self._stop.clear()
        if self._uart_port:
            self._start_input("UART", self._uart_port, "UartLink", self._receive_uart,
                              port=self._uart_port, baudrate=115200)
        if self._can_channel:
            self._start_input("CAN", self._can_channel, "CanLink", self._receive_can,
                              channel=self._can_channel, interface=self._can_interface,
                              bitrate=1000000, receive_own=False)

    def _start_input(self, name, device, link_type, receive, **options):
        with self._lock:
            self._inputs[name] = {"name": name, "device": device, "error": None}
        try:
            transports = import_module("..transport", __package__)
            link = getattr(transports, link_type)(**options)
        except Exception as exc:
            self._set_error(name, str(exc) or type(exc).__name__)
            return
        self._links.append(link)
        thread = threading.Thread(target=self._read, args=(name, link, receive), daemon=True)
        thread.start()
        self._threads.append(thread)

    def _set_error(self, name, error):
        with self._lock:
            self._inputs[name]["error"] = error

    def _read(self, name, link, receive):
        failed = False
        while not self._stop.is_set():
            try:
                receive(link)
            except Exception as exc:
                self._set_error(name, str(exc) or type(exc).__name__)
                failed = True
                self._stop.wait(0.25)
            else:
                if failed:
                    self._set_error(name, None)
                    failed = False

    def _receive_uart(self, link):
        data = link.recv(timeout=0.2)
        if data:
            for signals in self._parser.feed(data):
                if signals:
                    stamp = time.time()
                    for key, value in signals.items():
                        self._buf.push(f"imu.{key}", value, stamp)

    def _receive_can(self, link):
        frame = link.recv_frame(timeout=0.2)
        if frame is None:
            return
        stamp = time.time()
        try:
            parsed = self._frame_parser.parse(frame.arb_id, frame.data)
        except (ValueError, IndexError):
            parsed = {}
        with self._lock:
            self._can_frames.append({
                "t_ms": stamp * 1000,
                "id": frame.arb_id,
                "hex": frame.data.hex(" "),
                "parsed": parsed,
                "extended": frame.is_extended,
            })
        for key, value in parsed.items():
            self._buf.push(f"can.0x{frame.arb_id:X}.{key}", value, stamp)

    def status(self):
        with self._lock:
            inputs = [item.copy() for item in self._inputs.values()]
        return {"mode": "live", "label": " / ".join(item["device"] for item in inputs),
                "inputs": inputs}

    def recent_can_frames(self):
        with self._lock:
            return list(self._can_frames)

    def stop(self):
        self._stop.set()
        for thread in self._threads:
            thread.join(timeout=0.5)
        for link in self._links:
            try:
                link.close()
            except Exception as exc:
                print(f"关闭采集设备失败：{exc}", file=sys.stderr)
        self._threads.clear()
        self._links.clear()
        with self._lock:
            self._inputs.clear()
            self._can_frames.clear()
