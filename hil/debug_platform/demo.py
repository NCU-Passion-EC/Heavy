"""Run the same telemetry workspace with an entirely synthetic data source."""
import math
import threading
import time
from collections import deque

from .server import argument_parser, serve
from .signals import SignalBuffer


class DemoSource:
    def __init__(self, buffer):
        self.buffer = buffer
        self.frames = deque(maxlen=500)
        self.lock = threading.Lock()
        self.finished = threading.Event()

    def start(self):
        now = time.time()
        for index in range(201):
            elapsed = index / 20
            self._sample(now - 10 + elapsed, elapsed, index)
        self.thread = threading.Thread(target=self._simulate, daemon=True)
        self.thread.start()

    def _simulate(self):
        start = time.monotonic()
        index = 201
        while not self.finished.wait(0.05):
            self._sample(time.time(), 10 + time.monotonic() - start, index)
            index += 1

    def _sample(self, stamp, t, index):
        values = {
            "imu.pitch": round(0.52 * math.sin(t * 2.1) + 0.08 * math.sin(t * 7), 4),
            "imu.yaw": round(0.64 * math.cos(t * 1.65), 4),
            "demo.roll": round(0.19 * math.sin(t * 3.2 + 0.4), 4),
            "demo.temperature": round(35 + 2 * math.sin(t * 0.16), 2),
            "demo.voltage": round(24 + 0.35 * math.sin(t * 1.2), 2),
        }
        for name, value in values.items():
            self.buffer.push(name, value, stamp)
        if index % 4 == 0:
            arb_id = (0x201, 0x202, 0x203)[(index // 4) % 3]
            data = bytes((index % 256, int(values["demo.temperature"]),
                          int(values["demo.voltage"] * 10), 0, 0, 0, 0, 0))
            with self.lock:
                self.frames.append({"t_ms": stamp * 1000, "id": arb_id, "hex": data.hex(" "),
                                    "extended": False, "parsed": {"count": index % 256}})

    def status(self):
        return {"mode": "demo", "label": "离线模拟", "inputs": []}

    def recent_can_frames(self):
        with self.lock:
            return list(self.frames)

    def stop(self):
        self.finished.set()
        self.thread.join()


def main(argv=None):
    args = argument_parser("调试平台离线演示").parse_args(argv)
    buffer = SignalBuffer(window_seconds=60)
    serve(args, buffer, DemoSource(buffer))


if __name__ == "__main__":
    main()
