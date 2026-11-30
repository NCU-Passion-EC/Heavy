"""HIL 框架离线自测：不碰硬件，验证纯软件层。

跑法（两种都行）：
    cd hil && python3 tests_offline.py          # 直接跑
    python3 -m hil --offline-only              # 走统一入口

覆盖：
  1. CRC16（MCRF4XX）与固件 check 值一致
  2. 遥控帧组帧 <-> 解码往返
  3. 0x110 广播帧解析
  4. 配置驱动组帧/解析
  5. 断言库
"""
import sys

# 兼容两种导入方式：作为包内模块（相对导入）或直接运行（绝对导入）
try:
    from .protocol.crc import crc16, crc16_check, append_crc16
    from .protocol.remote_frame import build_remote_frame
    from .protocol.constants import decode_remote_broadcast, PAUSE_BUTTON_PRESS
    from .monitor import assertors
except ImportError:
    sys.path.insert(0, "..")
    from protocol.crc import crc16, crc16_check, append_crc16
    from protocol.remote_frame import build_remote_frame
    from protocol.constants import decode_remote_broadcast, PAUSE_BUTTON_PRESS
    from monitor import assertors


def test_crc():
    assert crc16(b"123456789") == 0x6F91, "CRC check 值应 0x6F91"
    f = append_crc16(b"123456789")
    assert crc16_check(f), "CRC 往返应通过"


def test_remote_frame_roundtrip():
    for vals in [(1024, 1024, 1024, 1024), (1500, 800, 1024, 1800),
                 (2047, 0, 660, 2047), (0, 2047, 2047, 0)]:
        ch0, ch1, ch2, ch3 = vals
        frame = build_remote_frame(ch0=ch0, ch1=ch1, ch2=ch2, ch3=ch3)
        assert len(frame) == 21 and crc16_check(frame)
        p = frame[2:19]
        r0 = (p[0] | p[1] << 8) & 0x7FF
        r1 = ((p[1] >> 3) | p[2] << 5) & 0x7FF
        r2 = ((p[2] >> 6) | p[3] << 2 | p[4] << 10) & 0x7FF
        r3 = ((p[4] >> 1) | p[5] << 7) & 0x7FF
        assert (r0, r1, r2, r3) == vals, f"{vals} -> {(r0, r1, r2, r3)}"


def test_decode_remote_broadcast():
    # 构造一帧 0x110：key=0x1234, ch2=0x5678, ch3=0x9ABC, mode=2, toggle=3, flags=0x8F
    data = bytes([0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, (3 << 4) | 2, 0x8F])
    d = decode_remote_broadcast(data)
    assert d["key"] == 0x1234
    assert d["ch2"] == 0x5678
    assert d["ch3"] == 0x9ABC
    assert d["mode_selection"] == 2
    assert d["switch_toggle"] == 3
    assert d["status_flags"] == 0x8F
    assert d["mode_selection"] == PAUSE_BUTTON_PRESS


def test_config_driven():
    """配置驱动版组帧/解析，应与硬编码版一致。"""
    try:
        from .protocol.config import load_config
        from .protocol.frame_builder import FrameBuilder
        from .protocol.frame_parser import FrameParser
    except ImportError:
        from protocol.config import load_config
        from protocol.frame_builder import FrameBuilder
        from protocol.frame_parser import FrameParser

    cfg = load_config()
    fb = FrameBuilder(cfg)
    parser = FrameParser(cfg)

    kwargs_new = dict(channels=(1500, 800, 1024, 1800), switch_toggle=2,
                      pause_button=1, right_button=1, dial_wheel=500,
                      trigger_button=1, key=0x0005)
    kwargs_old = dict(ch0=1500, ch1=800, ch2=1024, ch3=1800, switch_toggle=2,
                      pause_button=1, right_button=1, dial_wheel=500,
                      trigger_button=1, key=0x0005)
    new_frame = fb.build_remote(**kwargs_new)
    old_frame = build_remote_frame(**kwargs_old)
    assert new_frame == old_frame, "配置驱动版应与硬编码版一致"
    assert crc16_check(new_frame)

    d = parser.parse(0x110, bytes([0x02, 0x01, 0x12, 0x34, 0xFE, 0xDC, 0x21, 0x8F]))
    assert d["mode_selection"] == 1 and d["switch_toggle"] == 2
    assert d["key"] == 0x0201


def test_assertors():
    assertors.reset()
    assertors.check(True, "这条该过")
    assert assertors.report() == 0
    # 触发一次失败，确认 report 返回 1
    assertors.reset()
    try:
        assertors.check_eq(1, 2, "1 != 2")
    except assertors.AssertionFailure:
        pass
    assert assertors.report() == 1


if __name__ == "__main__":
    tests = [
        ("CRC16", test_crc),
        ("遥控帧往返", test_remote_frame_roundtrip),
        ("0x110 解析", test_decode_remote_broadcast),
        ("配置驱动组帧/解析", test_config_driven),
        ("断言库", test_assertors),
    ]
    failed = 0
    for name, fn in tests:
        try:
            fn()
            print(f"  ✓ {name}")
        except AssertionError as e:
            failed += 1
            print(f"  ✗ {name}: {e}")
    print()
    if failed == 0:
        print("离线自测全部通过 ✓")
    else:
        print(f"{failed} 项失败")
    sys.exit(failed)
