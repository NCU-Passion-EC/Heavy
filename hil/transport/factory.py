"""CAN 链路工厂：按传输后端名创建统一的 CAN link。

HIL 现场有两条 CAN 链路：
  - socketcan：Linux 标准 CAN（can0/slcan0/vcan0），走 python-can
  - damiao：达妙 USB-CAN 适配器（2e88:4603）的串口桥协议，走 pyserial，
    channel 参数此时是串口设备名（如 /dev/ttyACM0），而非 can0

两种链路都实现同一接口（send_frame / recv_frame / close），
上层用例、假电机、CAN 监听器只需拿到 link，不关心底层是谁。

用法：
    from hil.transport.factory import create_can_link
    link = create_can_link("damiao", "/dev/ttyACM0", bitrate=1000000)
    # 或
    link = create_can_link("socketcan", "can0", interface="socketcan")
"""
from __future__ import annotations


def create_can_link(transport: str = "socketcan", channel: str = None,
                    interface: str = "socketcan", bitrate: int = 1000000,
                    receive_own: bool = True):
    """按 transport 名创建 CAN link。

    参数：
      transport   "socketcan" 或 "damiao"
      channel     socketcan 填 can0/slcan0；damiao 填串口设备名 /dev/ttyACM0
      interface   仅 socketcan 使用（socketcan/slcan 等）
      bitrate     CAN 波特率
      receive_own 仅 socketcan 使用（是否接收自己发出的帧）

    返回：实现了 send_frame/recv_frame/close 的链路对象。
    """
    if transport == "damiao":
        from .damiao_link import DamiaoCanLink
        return DamiaoCanLink(port=channel, bitrate=bitrate)
    if transport == "socketcan":
        from .can_link import CanLink
        return CanLink(channel=channel, interface=interface,
                       bitrate=bitrate, receive_own=receive_own)
    raise ValueError(f"未知 CAN 传输后端：{transport}（可选 socketcan / damiao）")
