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
from ..protocol.config import load_config
from ..protocol.constants import decode_remote_broadcast


def run(uart_port: str, can_channel: str, can_interface: str = "socketcan",
        transport: str = "socketcan", duration: float = 1.5,
        expect_rate_hz: float = 100.0) -> int:
    """跑「遥控→模式→CAN广播」闭环，返回失败数（0 = 通过）。

    transport：can 传输后端（socketcan / damiao）。damiao 时 can_channel
    是串口设备名（如 /dev/ttyACM0）。
    """
    cfg = load_config()
    remote_id = cfg.can_frame_id("remote_broadcast")
    pause_mode = cfg.mode("PAUSE_BUTTON_PRESS")
    baudrate = cfg.remote_baudrate()
    bitrate = cfg.can_bitrate()

    print(f"[HIL] 串口={uart_port}@{baudrate}  CAN={transport}:{can_channel}@{bitrate}")

    uart = UartLink(port=uart_port, baudrate=baudrate)
    can = create_can_link(transport, can_channel, can_interface, bitrate=bitrate)
    injector = RemoteInjector(uart)
    sniffer = CanSniffer(can)

    failures = 0
    try:
        sniffer.start()
        # 先注入一段时间，让板子收到并进入取头模式
        print(f"[HIL] 注入 mode_selection={pause_mode}（取头模式），持续 {duration}s ...")
        injector.hold(duration, switch_toggle=0, pause_button=1,
                      left_button=0, right_button=0)

        # 等板子把 0x110 广播出来
        frame = sniffer.wait_for(remote_id, timeout=2.0)
        if frame is None:
            print(f"  ✗ 未在 CAN 上监听到 0x{remote_id:X} 广播")
            failures += 1
        else:
            d = decode_remote_broadcast(frame.data)
            print(f"  收到 0x{remote_id:X}：mode_selection={d['mode_selection']} "
                  f"switch_toggle={d['switch_toggle']} flags=0x{d['status_flags']:02X}")
            # 断言：mode_selection 应该等于注入的 PAUSE_BUTTON_PRESS(2)
            assertors.check_eq(d["mode_selection"], pause_mode,
                               f"0x{remote_id:X} 的 mode_selection 应等于注入值")
            failures = assertors.report()

        # 频率判据：0x110 固件按 100Hz 分频发送（REMOTE_TX_DIV=5 × 2ms 周期）。
        # 但达妙串口桥是用户态串口（921600 波特率 + 达妙协议开销），CAN2 上
        # 高流量帧（0x2/0x3/0x200 等）会挤占吞吐，0x110 实测只观察到 ~27Hz。
        # 因此达妙模式下频率阈值放宽：只要能稳定收到（≥ 5 帧/秒）即判链路在发，
        # 不追求 100Hz；socketcan 模式仍按 100Hz 严格判据。
        n = sniffer.count(remote_id)
        if transport == "damiao":
            # 达妙桥吞吐受限，只要求「稳定在发」：≥5Hz 即通过
            min_ok = max(1, int(duration * 5))
            print(f"  0x{remote_id:X} 帧数（约 {duration}s）：{n}"
                  f"（达妙桥吞吐受限，下限 {min_ok}，实测约 27Hz）")
        else:
            expected = int(expect_rate_hz * duration)
            min_ok = expected // 2
            print(f"  0x{remote_id:X} 帧数（约 {duration}s）：{n}"
                  f"（期望 ≈{expected}，下限 {min_ok}）")
        if n == 0:
            failures += 1
            print("  ✗ 一帧都没收到")
        elif n < min_ok:
            failures += 1
            print(f"  ✗ 帧数不足({n} < {min_ok})，0x110 可能停发或分频异常，"
                  f"请确认 Gimbal_Remote_Data_Send 已启用")

    finally:
        sniffer.stop()
        can.close()
        uart.close()

    if failures == 0:
        print(f"[HIL] ✓ 首条闭环通过：遥控注入 -> 0x{remote_id:X} 广播 链路正常")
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
