"""信号缓冲：管理「信号名 → (时间戳, 值) 时间序列」。

波形平台的核心数据模型。每个信号保留最近 window_seconds 秒的采样，
供前端实时数值显示 + Canvas 波形绘制。

设计：
  - push(name, value, t)：追加一个采样点
  - series(name)：返回 [(t, v), ...] 供绘图
  - latest(name)：最新值
  - names()：所有信号名

线程安全：前端轮询 /api 与数据源线程并发访问，用锁保护。
"""
import threading
import time
from collections import defaultdict, deque


class SignalBuffer:
    def __init__(self, window_seconds: float = 10.0):
        self._window = window_seconds
        self._data = defaultdict(deque)   # name -> deque[(t, v)]
        self._lock = threading.Lock()

    def push(self, name: str, value, t: float = None) -> None:
        if t is None:
            t = time.time()
        with self._lock:
            self._data[name].append((t, value))
            self._trim(name)

    def _trim(self, name: str) -> None:
        """裁掉窗口外的旧数据。"""
        q = self._data[name]
        cutoff = time.time() - self._window
        while q and q[0][0] < cutoff:
            q.popleft()

    def series(self, name: str) -> list:
        with self._lock:
            return list(self._data.get(name, []))

    def latest(self, name: str):
        with self._lock:
            q = self._data.get(name)
            return q[-1][1] if q else None

    def names(self) -> list:
        with self._lock:
            return sorted(self._data.keys())

    def snapshot(self) -> dict:
        """给前端的完整快照：{name: [(t, v), ...]}。

        t 转成相对毫秒（以当前时间为 0），方便前端直接画。
        """
        now = time.time()
        out = {}
        with self._lock:
            for name, q in self._data.items():
                out[name] = [(round((t - now) * 1000, 1), v) for t, v in q]
        return out
