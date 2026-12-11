"""首条 HIL 闭环用例：遥控 → 模式 → CAN 广播。

验证链：上位机通过 VT13 串口注入遥控帧（mode_selection=PAUSE，取头模式）
       -> 云台真板解析 -> 云台在 CAN2 上广播 0x110 -> 上位机监听 CAN，
       断言 0x110 的 mode_selection 字节正确。

这是路线 A 的最小闭环，跑通即证明「串口注入 + CAN 监听 + 断言」框架成立。
"""
import sys
import time

from ..transport import UartLink, create_can_link
from ..inject.remote_injector import RemoteInjector
from ..monitor.can_sniffer import CanSniffer
from ..monitor import assertors
from ..protocol.constants import (
    REMOTE_DATA_ID, PAUSE_BUTTON_PRESS, decode_remote_broadcast,
)


def run(uart_port: str, can_channel: str, can_interface: str = "socketcan",
        transport: str = "socketcan", duration: float = 1.5) -> int:
    """跑「遥控→模式→CAN广播」闭环，返回失败数（0 = 通过）。

    transport：can 传输后端（socketcan / damiao）。damiao 时 can_channel
    是串口设备名（如 /dev/ttyACM0）。
    """
    print(f"[HIL] 串口={uart_port}  CAN={transport}:{can_channel}")

    uart = UartLink(port=uart_port, baudrate=921600)
    can = create_can_link(transport, can_channel, can_interface, bitrate=1000000)
    injector = RemoteInjector(uart)
    sniffer = CanSniffer(can)

    failures = 0
    try:
        sniffer.start()
        # 先注入一段时间，让板子收到并进入取头模式
        print(f"[HIL] 注入 mode_selection={PAUSE_BUTTON_PRESS}（取头模式），持续 {duration}s ...")
        injector.hold(duration, switch_toggle=0, pause_button=1,
                      left_button=0, right_button=0)

        # 等板子把 0x110 广播出来
        frame = sniffer.wait_for(REMOTE_DATA_ID, timeout=2.0)
        if frame is None:
            print("  ✗ 未在 CAN 上监听到 0x110 广播")
            failures += 1
        else:
            d = decode_remote_broadcast(frame.data)
            print(f"  收到 0x110：mode_selection={d['mode_selection']} "
                  f"switch_toggle={d['switch_toggle']} flags=0x{d['status_flags']:02X}")
            # 断言：mode_selection 应该等于注入的 PAUSE_BUTTON_PRESS(2)
            assertors.check_eq(d["mode_selection"], PAUSE_BUTTON_PRESS,
                               "0x110 的 mode_selection 应等于注入值")
            failures = assertors.report()

        # 频率粗查：0x110 应该 ~100Hz（10ms 一帧），1.5s 大约收到几十帧
        n = sniffer.count(REMOTE_DATA_ID)
        print(f"  0x110 帧数（约 {duration}s）：{n}")
        if n == 0:
            failures += 1
            print("  ✗ 一帧都没收到")
        elif n < 10:
            print(f"  ⚠ 帧数偏少({n})，可能 0x110 停发或分频异常，请确认 Gimbal_Remote_Data_Send 已启用")

    finally:
        sniffer.stop()
        can.close()
        uart.close()

    if failures == 0:
        print("[HIL] ✓ 首条闭环通过：遥控注入 -> 0x110 广播 链路正常")
    else:
        print(f"[HIL] ✗ {failures} 处失败")
    return failures


def main(argv):
    if len(argv) < 3:
        print("用法: python -m hil.cases.remote_to_can <串口设备> <CAN通道> [CAN接口] [transport]")
        print("  例: python -m hil.cases.remote_to_can /dev/ttyUSB0 can0 socketcan")
        print("      python -m hil.cases.remote_to_can /dev/ttyUSB0 /dev/ttyACM0 socketcan damiao")
        return 2
    uart_port = argv[0]
    can_channel = argv[1]
    can_interface = argv[2] if len(argv) > 2 else "socketcan"
    transport = argv[3] if len(argv) > 3 else "socketcan"
    return run(uart_port, can_channel, can_interface, transport)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
