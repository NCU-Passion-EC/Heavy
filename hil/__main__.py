"""HIL 统一测试入口：一键跑所有用例，出汇总报告。

用法（在 Code/Heavy 目录下）：
    python3 -m hil --uart /dev/ttyUSB0 --can can0 --iface socketcan

不带参数则只跑离线自测（不碰硬件）。
"""
import argparse
import sys

from .protocol.config import load_config


def _offline_self_test() -> int:
    """跑离线自测（不碰硬件）。"""
    from . import tests_offline
    failed = 0
    tests = [
        ("CRC16", tests_offline.test_crc),
        ("遥控帧往返", tests_offline.test_remote_frame_roundtrip),
        ("0x110 解析", tests_offline.test_decode_remote_broadcast),
        ("配置驱动组帧/解析", tests_offline.test_config_driven),
        ("断言库", tests_offline.test_assertors),
    ]
    print("\n== 离线自测（不碰硬件）==")
    for name, fn in tests:
        try:
            fn()
            print(f"  ✓ {name}")
        except AssertionError as e:
            failed += 1
            print(f"  ✗ {name}: {e}")
    return failed


def _run_hardware(uart_port, can_channel, can_interface) -> int:
    """跑所有硬件在环用例。"""
    from .cases import remote_to_can
    from .cases import version_frame

    total = 0
    print("\n== 硬件在环用例 ==")

    for name, fn in [
        ("遥控→模式→CAN广播", lambda: remote_to_can.run(uart_port, can_channel, can_interface)),
        ("版本帧 0x150 监听", lambda: version_frame.run(can_channel, can_interface)),
    ]:
        print(f"\n[case] {name}")
        try:
            total += fn()
        except Exception as e:  # noqa: BLE001
            print(f"  ✗ 用例异常：{type(e).__name__}: {e}")
            total += 1

    return total


def main(argv=None):
    ap = argparse.ArgumentParser(description="HIL 统一测试入口")
    ap.add_argument("--uart", help="串口设备，如 /dev/ttyUSB0")
    ap.add_argument("--can", help="CAN 通道，如 can0")
    ap.add_argument("--iface", default="socketcan", help="CAN 接口类型")
    ap.add_argument("--offline-only", action="store_true", help="只跑离线自测")
    args = ap.parse_args(argv)

    # 先加载配置，确认协议配置合法
    cfg = load_config()
    print(f"HIL 测试框架 · 配置：{cfg.name}")

    if args.offline_only or (args.uart is None and args.can is None):
        failed = _offline_self_test()
    else:
        if args.uart is None or args.can is None:
            print("错误：硬件测试需要同时提供 --uart 和 --can")
            return 2
        failed = _run_hardware(args.uart, args.can, args.iface)

    print()
    if failed == 0:
        print("全部通过 ✓")
    else:
        print(f"{failed} 处失败 ✗")
    return failed


if __name__ == "__main__":
    sys.exit(main())
