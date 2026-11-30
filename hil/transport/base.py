"""HIL 传输层抽象。

所有真实 I/O（串口、USB-CAN）都实现同一个 Link 接口，上层注入器/监听器
只依赖这个接口，不关心底层是串口还是 CAN。这样换板子、换通道都不改用例。

约定：
  - send(bytes)：把一段字节发出去，返回实际发送字节数。
  - recv(timeout)：阻塞最多 timeout 秒，收到就返回 bytes（可能分多次到，
    由具体实现负责读到"一帧/一段"）；超时返回 b""。
  - close()：释放资源。
"""
from abc import ABC, abstractmethod


class Link(ABC):
    """板子无关的 I/O 通道抽象。"""

    name = "abstract"

    @abstractmethod
    def send(self, data: bytes) -> int:
        """发送字节，返回发送字节数。"""

    @abstractmethod
    def recv(self, timeout: float = 1.0) -> bytes:
        """接收字节，超时返回 b""。"""

    @abstractmethod
    def close(self) -> None:
        """关闭并释放资源。"""

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
        return False
