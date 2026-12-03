"""供多个采集线程共用的有界信号记录。时间戳以 Unix 秒写入。"""
import math
import threading
from collections import deque
from itertools import islice
from operator import itemgetter
from time import time


class SignalBuffer:
    def __init__(self, window_seconds: float = 10.0, *, max_samples: int = 65536):
        if not math.isfinite(window_seconds) or window_seconds <= 0:
            raise ValueError("window_seconds must be finite and positive")
        if not isinstance(max_samples, int) or max_samples < 1:
            raise ValueError("max_samples must be a positive integer")
        self._window = window_seconds
        self._samples = deque(maxlen=max_samples)
        self._cursor = 0
        self._lock = threading.Lock()

    def push(self, name: str, value, t: float = None) -> None:
        """写入一个样本。忽略已过期的样本，未来的时间戳按接收时间计。"""
        if t is not None and not math.isfinite(t):
            raise ValueError("sample time must be finite")
        with self._lock:
            now = time()
            cutoff = now - self._window
            self._trim(cutoff)
            stamp = now if t is None else min(t, now)
            if stamp >= cutoff:
                self._cursor += 1
                self._samples.append((stamp, name, value, self._cursor))

    def _trim(self, cutoff):
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()

    def _read(self, after=None, *, with_sequence=False):
        """在同一把锁内固定时间窗、游标与记录，随后在锁外整理结果。"""
        with self._lock:
            now = time()
            cutoff = now - self._window
            self._trim(cutoff)
            cursor = self._cursor
            first = cursor - len(self._samples)
            reset = after is None or not first <= after <= cursor
            if reset:
                samples = list(self._samples)
            else:
                # 从尾部读取刚到达的样本，小步轮询的成本与增量大小成正比。
                samples = list(islice(reversed(self._samples), cursor - after))
        if not reset:
            samples.reverse()
        # 采集线程可写入稍早的时间戳，队列中间也可能有刚刚过期的样本。
        series = {}
        for stamp, name, value, sequence in samples:
            if stamp >= cutoff:
                point = (stamp, value, sequence) if with_sequence else (stamp, value)
                series.setdefault(name, []).append(point)
        for points in series.values():
            points.sort(key=itemgetter(0))
        return now, cursor, reset, series, first

    def capture(self, after=None, *, with_sequence=False) -> dict:
        """返回统一时间窗中的信号，时间单位为 Unix 毫秒。

        首次读取或游标超出缓冲范围时 reset 为 True，应替换客户端窗口。
        其他读取仅包含 after 之后的新点；即使增量为空，now_ms 也会前进。
        with_sequence 为每个点附上顺序号，floor 是最近一次淘汰的顺序号上界。
        """
        now, cursor, reset, series, first = self._read(after, with_sequence=with_sequence)
        return {
            "now_ms": now * 1000,
            "window_ms": self._window * 1000,
            "cursor": cursor,
            "floor": first,
            "reset": reset,
            "series": {
                name: [(stamp * 1000, *sample) for stamp, *sample in points]
                for name, points in series.items()
            },
        }

    def series(self, name: str) -> list:
        """返回一个信号在当前时间窗中的 (Unix 秒, 值)。"""
        return self._read()[3].get(name, [])

    def latest(self, name: str):
        points = self.series(name)
        return points[-1][1] if points else None

    def names(self) -> list:
        return sorted(self._read()[3])

    def snapshot(self) -> dict:
        """旧版绘图 API，返回各点相对于同一快照时刻的毫秒数。"""
        now, _, _, series, _ = self._read()
        return {
            name: [(round((stamp - now) * 1000, 1), value) for stamp, value in points]
            for name, points in series.items()
        }
