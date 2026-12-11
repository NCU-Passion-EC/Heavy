"""版本帧监听用例：监听云台 CAN2 上的 0x150 版本广播（1Hz）。

纯监听，不注入、不碰固件。板子上电后 Gimbal_Version_Data_Send 会以 1Hz
广播版本号，本用例抓一帧并断言字节编排合理（major/minor/patch 都是小整数、
dirty 是 0/1、sha4 是 4 个 ASCII 可见字符）。

用法：
    python3 -m hil.cases.version_frame can0 socketcan
"""
import sys

from ..transport import create_can_link
from ..monitor.can_sniffer import CanSniffer
from ..monitor import assertors
from ..protocol.constants import VERSION_DATA_ID
from ..protocol.config import load_config
from ..protocol.frame_parser import FrameParser


def run(can_channel: str, can_interface: str = "socketcan",
        transport: str = "socketcan", timeout: float = 3.0) -> int:
    print(f"[HIL] 监听 CAN={transport}:{can_channel} 的 0x150 版本帧 ...")

    cfg = load_config()
    parser = FrameParser(cfg)
    can = create_can_link(transport, can_channel, can_interface, bitrate=1000000)
    sniffer = CanSniffer(can)

    failures = 0
    try:
        sniffer.start()
        frame = sniffer.wait_for(VERSION_DATA_ID, timeout=timeout)
        if frame is None:
            print(f"  ✗ {timeout}s 内未监听到 0x150 版本帧")
            return 1

        d = parser.parse(VERSION_DATA_ID, frame.data)
        print(f"  收到 0x150：{d}")
        # 断言字段合理性
        assertors.reset()
        assertors.check(d["major"] <= 99, "major 应在合理范围")
        assertors.check(d["minor"] <= 99, "minor 应在合理范围")
        assertors.check(d["patch"] <= 99, "patch 应在合理范围")
        assertors.check(d["dirty"] in (0, 1), "dirty 应为 0/1")
        assertors.check(len(d["sha4"]) == 4, "sha4 应为 4 字节 ASCII")
        failures = assertors.report()

    finally:
        sniffer.stop()
        can.close()

    if failures == 0:
        print("  版本帧监听通过 ✓")
    return failures


def main(argv):
    if len(argv) < 1:
        print("用法: python -m hil.cases.version_frame <CAN通道> [CAN接口] [transport]")
        return 2
    can_channel = argv[0]
    can_interface = argv[1] if len(argv) > 1 else "socketcan"
    transport = argv[2] if len(argv) > 2 else "socketcan"
    return run(can_channel, can_interface, transport)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
