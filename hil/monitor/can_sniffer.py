"""CAN 监听器：抓取一段时间内某条总线上的帧，按 ID 过滤、计数。

配合 CanLink 使用。测试用例里典型用法：

    from hil.monitor.can_sniffer import CanSniffer
    sniffer = CanSniffer(can_link)
    sniffer.start()                  # 后台开始记录
    ...注入激励、等待...
    frames = sniffer.frames_for(0x110)   # 取某 ID 的所有帧
    sniffer.stop()
"""
import threading
import time
from collections import defaultdict

from ..transport.can_link import CanLink, CanFrame


class CanSniffer:
    """后台线程持续收 CAN 帧，按 ID 归集。"""

    def __init__(self, link: CanLink):
        self._link = link
        self._frames = defaultdict(list)   # id -> list[CanFrame]
        self._all = []                     # 所有帧，按到达顺序
        self._lock = threading.Lock()
        self._thread = None
        self._running = False

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self) -> None:
        while self._running:
            frame = self._link.recv_frame(timeout=0.1)
            if frame is None:
                continue
            with self._lock:
                self._frames[frame.arb_id].append(frame)
                self._all.append(frame)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def clear(self) -> None:
        with self._lock:
            self._frames.clear()
            self._all.clear()

    def frames_for(self, arb_id: int) -> list:
        with self._lock:
            return list(self._frames.get(arb_id, []))

    def count(self, arb_id: int) -> int:
        return len(self.frames_for(arb_id))

    def last(self, arb_id: int):
        frames = self.frames_for(arb_id)
        return frames[-1] if frames else None

    def wait_for(self, arb_id: int, timeout: float = 2.0) -> "CanFrame | None":
        """阻塞直到收到指定 ID 的帧（或超时）。"""
        deadline = time.time() + timeout
        while time.time() < deadline:
            frames = self.frames_for(arb_id)
            if frames:
                return frames[-1]
            time.sleep(0.01)
        return None

    def all_frames_by_id(self) -> dict:
        """返回 {arb_id: [CanFrame, ...]} 的快照（遍历统计用）。"""
        with self._lock:
            return {k: list(v) for k, v in self._frames.items()}
