"""CAN 链路多路分发（fan-out）：一个底层链路的帧广播给多个订阅者。

背景：
  socketcan 是内核态、天然支持多进程/多句柄同时收发；但达妙 USB-CAN 是
  用户态独占串口（/dev/ttyACM0），同一时刻只能有一个进程 open 并读它。
  若 sniffer 和 FakeMotorRunner 各自 new 一个 DamiaoCanLink，两个串口句柄
  会争抢串口数据——一帧只能被其中一个读走，导致「反馈帧 0 帧」这类假故障。

方案：
  FanoutCanLink 内部只开一个底层 link，用一个后台线程持续 recv_frame，
  把每一帧复制后通过线程安全队列广播给所有订阅者（subscribe() 返回的
  子 link）。子 link 的 send_frame 透传到底层 link（串口写加锁，避免并发
  交叉写坏帧）。

这样 sniffer 和 runner 各持一个子 link，都能看到同一份完整帧流，
  互不抢帧。socketcan 场景也兼容（等价于各开各的，但统一用 fan-out 更省）。

用法：
    from hil.transport.fanout import FanoutCanLink
    hub = FanoutCanLink(transport="damiao", channel="/dev/ttyACM0", bitrate=1000000)
    sniffer_link = hub.subscribe()
    runner_link  = hub.subscribe()
    hub.start()
    ... 把 sniffer_link / runner_link 分别传给 CanSniffer / FakeMotorRunner ...
    hub.stop(); hub.close()
"""
from __future__ import annotations

import queue
import threading
import time

from .factory import create_can_link
from .damiao_link import CanFrame


class _SubLink:
    """订阅者视角的链路：recv_frame 从私有队列取，send_frame 透传。"""

    def __init__(self, hub: "FanoutCanLink"):
        self._hub = hub
        self._q: "queue.Queue" = queue.Queue(maxsize=10000)

    def recv_frame(self, timeout: float = 1.0):
        try:
            return self._q.get(timeout=timeout)
        except queue.Empty:
            return None

    def send_frame(self, arb_id: int, data: bytes,
                   is_extended: bool = False, is_remote: bool = False) -> None:
        self._hub._send(arb_id, data, is_extended, is_remote)

    def close(self) -> None:
        # 子 link 不拥有底层资源，关闭只清空队列，由 hub 统一收尾
        try:
            while True:
                self._q.get_nowait()
        except queue.Empty:
            pass


class FanoutCanLink:
    """单点接收 + 多路广播的 CAN 链路中枢。"""

    name = "fanout"

    def __init__(self, transport: str = "socketcan", channel: str = None,
                 interface: str = "socketcan", bitrate: int = 1000000,
                 receive_own: bool = True):
        self._link = create_can_link(transport, channel, interface,
                                     bitrate=bitrate, receive_own=receive_own)
        self._subs = []
        self._lock = threading.Lock()
        self._send_lock = threading.Lock()
        self._thread = None
        self._running = False

    def subscribe(self) -> _SubLink:
        """返回一个新的子 link，订阅后续所有接收帧。"""
        sub = _SubLink(self)
        with self._lock:
            self._subs.append(sub)
        return sub

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while self._running:
            frame = self._link.recv_frame(timeout=0.01)
            if frame is None:
                continue
            with self._lock:
                for sub in self._subs:
                    # 复制一份 CanFrame，避免订阅者之间共享可变对象
                    dup = CanFrame(
                        arb_id=frame.arb_id,
                        data=frame.data,
                        timestamp=frame.timestamp,
                        is_extended=frame.is_extended,
                    )
                    try:
                        sub._q.put_nowait(dup)
                    except queue.Full:
                        pass  # 订阅者消费太慢，丢帧（HIL 可接受，避免阻塞采集）

    def _send(self, arb_id: int, data: bytes,
              is_extended: bool = False, is_remote: bool = False) -> None:
        with self._send_lock:
            self._link.send_frame(arb_id, data, is_extended, is_remote)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    def close(self) -> None:
        self.stop()
        self._link.close()
