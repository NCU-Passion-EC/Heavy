"""HIL 统一测试入口：一键跑所有用例，出汇总报告。

用法（在 Code/Heavy 目录下）：
    # 跑硬件在环用例（socketcan）
    python3 -m hil --uart /dev/ttyUSB0 --can can0 --iface socketcan

    # 达妙 USB-CAN 串口桥（现场唯一可用链路，Zero 3W 上）
    python3 -m hil --uart /dev/ttyUSB0 --can /dev/ttyACM0 --transport damiao

    # 启动假电机（方案 B）：让被测板在没有真电机时也能闭环
    python3 -m hil --fake-motor --board gimbal --can can0
    python3 -m hil --fake-motor --board gimbal --can /dev/ttyACM0 --transport damiao

不带参数则只跑离线自测（不碰硬件）。
"""
import argparse
import sys
import time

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

    # 失败模式（离线部分）单独跑，失败计数合并
    from .cases import failure_modes
    failed += failure_modes.run_offline()
    return failed


def _run_hardware(uart_port, can_channel, can_interface, transport) -> int:
    """跑所有硬件在环用例。"""
    from .cases import remote_to_can
    from .cases import version_frame
    from .cases import motor_loop

    total = 0
    print("\n== 硬件在环用例 ==")

    for name, fn in [
        ("遥控→模式→CAN广播",
         lambda: remote_to_can.run(uart_port, can_channel, can_interface, transport)),
        ("版本帧 0x150 监听",
         lambda: version_frame.run(can_channel, can_interface, transport)),
        ("端到端电机闭环（假电机）",
         lambda: motor_loop.run(uart_port, can_channel, can_interface, transport)),
    ]:
        print(f"\n[case] {name}")
        try:
            total += fn()
        except Exception as e:  # noqa: BLE001
            print(f"  ✗ 用例异常：{type(e).__name__}: {e}")
            total += 1

    return total


def _run_fake_motor(board, can_channel, can_interface, transport, period, duration) -> int:
    """启动假电机 CAN 运行器（方案 B）。"""
    from .fake_motor.runner import build_bus, FakeMotorRunner
    bus = build_bus(board)
    print(f"\n== 假电机运行器（板={board}，电机数={len(bus.models())}，传输={transport}） ==")
    runner = FakeMotorRunner(bus, can_channel, can_interface, period,
                             transport=transport)
    try:
        runner.start()
        start = time.time()
        while True:
            if duration > 0 and time.time() - start >= duration:
                break
            time.sleep(0.5)
            st = runner.stats()
            print(f"\r  控制帧={st['control_rx']} 反馈帧={st['feedback_tx']}",
                  end="", flush=True)
    except KeyboardInterrupt:
        print("\n  收到中断，退出")
    finally:
        runner.stop()
    st = runner.stats()
    print(f"\n  结束：控制帧 {st['control_rx']}，反馈帧 {st['feedback_tx']}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="HIL 统一测试入口")
    ap.add_argument("--uart", help="串口设备，如 /dev/ttyUSB0")
    ap.add_argument("--can", help="CAN 通道，如 can0（达妙时填串口设备名，如 /dev/ttyACM0）")
    ap.add_argument("--iface", default="socketcan", help="CAN 接口类型")
    ap.add_argument("--transport", default="socketcan", choices=["socketcan", "damiao"],
                    help="CAN 传输后端：socketcan 或 damiao（达妙 USB-CAN 串口桥）")
    ap.add_argument("--offline-only", action="store_true", help="只跑离线自测")
    # 假电机（方案 B）
    ap.add_argument("--fake-motor", action="store_true", help="启动假电机 CAN 运行器")
    ap.add_argument("--board", default="gimbal", choices=["gimbal", "chassis", "full"],
                    help="假电机被测板类型")
    ap.add_argument("--period", type=float, default=0.001, help="假电机模型步进周期（秒）")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="假电机运行 N 秒后自动退出（0=一直运行）")
    args = ap.parse_args(argv)

    # 先加载配置，确认协议配置合法
    cfg = load_config()
    print(f"HIL 测试框架 · 配置：{cfg.name}")

    if args.fake_motor:
        if args.can is None:
            print("错误：假电机需要提供 --can 通道")
            return 2
        failed = _run_fake_motor(args.board, args.can, args.iface,
                                 args.transport, args.period, args.duration)
    elif args.offline_only or (args.uart is None and args.can is None):
        failed = _offline_self_test()
    else:
        if args.uart is None or args.can is None:
            print("错误：硬件测试需要同时提供 --uart 和 --can")
            return 2
        failed = _run_hardware(args.uart, args.can, args.iface, args.transport)

    print()
    if failed == 0:
        print("全部通过 ✓")
    else:
        print(f"{failed} 处失败 ✗")
    return failed


if __name__ == "__main__":
    sys.exit(main())
