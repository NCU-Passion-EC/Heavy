"""失败模式用例：验证 HIL 框架与协议层在异常输入下的拒绝/降级行为。

清单 P1-4 的落地。分两层：

A. 离线失败模式（不碰真板，纯软件，可直接进 CI）：
   A1. 坏 CRC 遥控帧 → 协议层 crc16_check 拒绝（不产生"合法帧"）
   A2. 达妙接收帧损坏（帧头/帧尾缺失、长度不足、粘连）→ parse_frames 正确丢弃
   A3. 达妙桥串口断开（SerialException）→ DamiaoCanLink.recv_frame 返回 None 而非崩溃
   A4. 未知传输后端 → create_can_link 抛 ValueError（fail-fast）

B. 真板失败模式（需 --uart/--can，真板接线后跑）：
   B1. 遥控断流降级：停止注入后，板上应停止在 CAN 上广播非零控制量
   B2. 错误模式不输出：注入非法 mode_selection，0x110 不应广播该非法值

设计原则：每个失败路径都有明确判据（断言），不是"跑一遍看有没有崩"。
离线部分全部可用 unittest 或直接调用验证，是失败模式的回归基线。
"""
import sys
import time

from ..protocol.crc import crc16_check, crc16, append_crc16
from ..protocol.remote_frame import build_remote_frame
from ..transport.factory import create_can_link
from ..transport.damiao_protocol import parse_frames, parse_recv_frame


# ---------------------------------------------------------------------------
# A. 离线失败模式（不碰硬件）
# ---------------------------------------------------------------------------

def _offline_tests():
    """返回 [(名称, 无参函数)]，函数内用 assert 表达判据。"""
    return [
        ("坏 CRC 遥控帧被拒绝", _test_bad_crc_rejected),
        ("达妙损坏帧正确丢弃", _test_damiao_corrupt_frames),
        ("达妙桥断开返回 None 不崩溃", _test_damiao_link_disconnect),
        ("未知传输后端 fail-fast", _test_unknown_transport),
    ]


def _test_bad_crc_rejected():
    """坏 CRC 遥控帧必须被 crc16_check 拒绝。

    固件 VT13_DecodeRemoteFrame 同样先验 CRC，坏 CRC 直接丢帧，
    不进入模式/摇杆解析。这里验证协议层这一判据本身成立。
    """
    good = build_remote_frame(ch0=1024, ch1=1024, ch2=1024, ch3=1024)
    assert crc16_check(good), "合法帧 CRC 应通过"

    # 翻转中间一个字节，CRC 必不通过
    bad = bytearray(good)
    bad[10] ^= 0xFF
    assert not crc16_check(bytes(bad)), "坏 CRC 帧必须被拒绝"

    # 截断帧（长度不足）也必须被拒绝
    assert not crc16_check(good[:10]), "截断帧必须被拒绝"

    # 手工拼一帧 CRC 全 0 的，也须被拒绝
    forged = bytearray(good)
    forged[-2] = 0x00
    forged[-1] = 0x00
    assert not crc16_check(bytes(forged)), "CRC 被清零的帧必须被拒绝"


def _test_damiao_corrupt_frames():
    """达妙接收帧损坏（帧头/帧尾/长度/粘连）必须被正确丢弃，不误解析。"""
    # 构造一帧合法的 16 字节接收帧：aa 11 08 <id LE 4B> <8B data> 55
    good = bytearray(16)
    good[0] = 0xAA
    good[1] = 0x11
    good[2] = 0x08            # dlc=8
    good[3:7] = (0x110).to_bytes(4, "little")
    good[7:15] = bytes(range(8))
    good[15] = 0x55

    parsed = parse_recv_frame(bytes(good))
    assert parsed is not None and parsed.arb_id == 0x110, "合法帧应正常解析"

    # 帧尾错误 → 丢弃
    bad_tail = bytearray(good)
    bad_tail[15] = 0x00
    frames, rem = parse_frames(bad_tail)
    assert frames == [], "帧尾错误应丢弃"

    # 帧头错误 → 丢弃
    bad_head = bytearray(good)
    bad_head[0] = 0xBB
    frames, rem = parse_frames(bad_head)
    assert frames == [], "帧头错误应丢弃"

    # 长度不足 16 字节 → 不产出完整帧，保留为剩余
    frames, rem = parse_frames(bytearray(good[:10]))
    assert frames == [], "长度不足不应产出帧"

    # 粘连：一坏一好，好的仍应被正确切出
    glue = bytearray()
    glue += bad_tail          # 坏帧（帧尾错）
    glue += good              # 紧跟好帧
    frames, rem = parse_frames(glue)
    assert len(frames) == 1 and parse_recv_frame(frames[0]).arb_id == 0x110, \
        "粘连流中应能切出合法帧、丢弃坏帧"


def _test_damiao_link_disconnect():
    """达妙串口断开（SerialException）时 recv_frame 应返回 None，不抛异常。"""
    from ..transport.damiao_link import DamiaoCanLink

    class _BrokenSer:
        """模拟已断开的串口：read 抛 SerialException，write 静默。"""
        timeout = 0.1

        def write(self, data):
            pass

        def read(self, n):
            # 复刻 serial.SerialException 的行为：直接抛一个异常
            raise OSError("device disconnected")

        def close(self):
            pass

    # 直接构造 link，然后替换内部 _ser 为断开态
    link = DamiaoCanLink.__new__(DamiaoCanLink)  # 跳过 __init__（它要真开串口）
    link._ser = _BrokenSer()
    link._buf = bytearray()
    # 断开时 recv_frame 应捕获 SerialException 并返回 None，而非崩溃
    assert link.recv_frame(timeout=0.1) is None, "断开应返回 None"
    link.close()


def _test_unknown_transport():
    """未知传输后端应 fail-fast（ValueError），而不是静默退回 socketcan。"""
    try:
        create_can_link("usb-can-pro", "x")
    except ValueError:
        return
    raise AssertionError("未知 transport 应抛 ValueError")


def run_offline() -> int:
    """跑全部离线失败模式，返回失败数。"""
    print("== 失败模式（离线，不碰硬件）==")
    failed = 0
    for name, fn in _offline_tests():
        try:
            fn()
            print(f"  ✓ {name}")
        except AssertionError as e:
            failed += 1
            print(f"  ✗ {name}: {e}")
    return failed


# ---------------------------------------------------------------------------
# B. 真板失败模式（需 --uart/--can）
# ---------------------------------------------------------------------------

def run_hardware(uart_port: str, can_channel: str, can_interface: str = "socketcan",
                 transport: str = "socketcan") -> int:
    """真板失败模式：遥控断流降级 + 错误模式不输出。返回失败数。

    需要真板接线（VT13 串口 + CAN）。测试逻辑：
      B1. 注入跟随模式一段时间 → 停止注入 → 观察 CAN 上的控制量是否归零/停发
      B2. 注入非法 mode_selection → 0x110 不应广播该非法值
    """
    from ..transport import UartLink, create_can_link as _mk
    from ..inject.remote_injector import RemoteInjector
    from ..monitor.can_sniffer import CanSniffer
    from ..monitor import assertors
    from ..protocol.config import load_config
    from ..protocol.constants import decode_remote_broadcast

    cfg = load_config()
    remote_id = cfg.can_frame_id("remote_broadcast")
    baudrate = cfg.remote_baudrate()
    bitrate = cfg.can_bitrate()

    uart = UartLink(port=uart_port, baudrate=baudrate)
    can = _mk(transport, can_channel, can_interface, bitrate=bitrate)
    injector = RemoteInjector(uart)
    sniffer = CanSniffer(can)

    failures = 0
    try:
        sniffer.start()

        # ---- B1. 遥控断流降级 ----
        print("[B1] 注入跟随模式 1.5s，然后停发 2s，观察 0x110 是否停发/归零")
        injector.hold(1.5, switch_toggle=2, pause_button=0, left_button=0, right_button=0)
        n_before = sniffer.count(remote_id)
        time.sleep(2.0)  # 停发期间，板上 500ms 断联阈值内应强制停机
        n_after = sniffer.count(remote_id)
        delta = n_after - n_before
        print(f"  停发前 0x{remote_id:X} 帧数={n_before}，停发 2s 后新增={delta}")
        # 断流后板子应停止广播（或至少不再增长）。这里只做"不增长"的弱判据，
        # 因为不同固件断联策略不同（停发 vs 继续发零值），硬判据需对照固件确认。
        assertors.check(delta == 0,
                        "遥控断流后 0x110 不应继续广播（应触发断联降级停发）")

        # ---- B2. 错误模式不输出 ----
        print("[B2] 注入非法 mode_selection，0x110 不应广播非法值")
        # 用一个不在合法集合里的组合：同时按多个模式按钮（理论上固件应拒绝/归一化）
        injector.hold(1.0, switch_toggle=0, pause_button=1, left_button=1, right_button=1)
        frame = sniffer.wait_for(remote_id, timeout=2.0)
        if frame is not None:
            d = decode_remote_broadcast(frame.data)
            # 合法 mode_selection 集合：LEFT=0 RIGHT=1 PAUSE=2 TRIGGER=4
            legal = {cfg.mode("LEFT_BUTTON_PRESS"), cfg.mode("RIGHT_BUTTON_PRESS"),
                     cfg.mode("PAUSE_BUTTON_PRESS"), cfg.mode("TRIGGER_BUTTON_PRESS")}
            print(f"  收到 0x{remote_id:X} mode_selection={d['mode_selection']}")
            assertors.check(d["mode_selection"] in legal,
                            f"0x{remote_id:X} 的 mode_selection 应是合法值之一，"
                            f"实际 {d['mode_selection']}")

        failures = assertors.report()
    finally:
        sniffer.stop()
        can.close()
        uart.close()

    return failures


# ---------------------------------------------------------------------------

def main(argv):
    if len(argv) == 0:
        return run_offline()
    if argv[0] in ("--hardware", "-hw"):
        if len(argv) < 3:
            print("用法: python -m hil.cases.failure_modes --hardware <串口> <CAN通道> [CAN接口] [transport]")
            return 2
        uart_port = argv[1]
        can_channel = argv[2]
        can_interface = argv[3] if len(argv) > 3 else "socketcan"
        transport = argv[4] if len(argv) > 4 else "socketcan"
        return run_hardware(uart_port, can_channel, can_interface, transport)
    print("用法: python -m hil.cases.failure_modes           # 离线失败模式")
    print("      python -m hil.cases.failure_modes --hardware <串口> <CAN> [CAN接口] [transport]")
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
