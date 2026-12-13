"""版本帧监听用例：监听云台 CAN2 上的 0x150 版本广播（1Hz）。

纯监听，不注入、不碰固件。板子上电后 Gimbal_Version_Data_Send 会以 1Hz
广播版本号，本用例抓一帧并断言：
  1. 字节编排合理（major/minor/patch 小整数、dirty 0/1、sha4 是 4 字节 ASCII）
  2. （可选）sha4 与期望固件标识一致 —— 期望值按优先级来自
     --expect-sha4 参数 / hil_config.json 的 expected_version 段 /
     MANIFEST.json 的 repo 前 4 字节。三者都没有时只做格式校验，
     并在输出里明确提示「未做版本绑定」。

sha4 语义（对照 communication.h 与 version.h）：
  0x150 帧 [3..6] = BUILD_GIT_SHA8 的前 4 个 ASCII 字符（如 "dc93"），
  即完整 git SHA 的前 4 字节。故比对时把期望 repo SHA 截前 4 字节即可。

用法：
    python3 -m hil.cases.version_frame can0 socketcan
    python3 -m hil.cases.version_frame can0 socketcan socketcan dc93
"""
import json
import os
import sys

from ..transport import create_can_link
from ..monitor.can_sniffer import CanSniffer
from ..monitor import assertors
from ..protocol.config import load_config
from ..protocol.frame_parser import FrameParser


def _expected_sha4(explicit: str, cfg) -> str:
    """按优先级取期望 sha4（4 个 ASCII 字符），无来源返回 None。

    优先级：--expect-sha4 参数 > hil_config.json 的 expected_version.sha4
    > MANIFEST.json 的 repo 前 4 字节。
    """
    if explicit:
        return explicit.strip()[:4]

    ev = cfg.get("expected_version")
    if ev and ev.get("sha4"):
        return str(ev["sha4"])[:4]

    # MANIFEST.json 在仓库根目录，release 时由 make-manifest.sh 生成
    manifest = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__)))), "MANIFEST.json")
    if os.path.exists(manifest):
        try:
            with open(manifest, encoding="utf-8") as f:
                repo_sha = json.load(f).get("repo", "")
            if repo_sha and repo_sha != "n/a":
                return repo_sha[:4]
        except (OSError, ValueError, json.JSONDecodeError):
            pass
    return None


def run(can_channel: str, can_interface: str = "socketcan",
        transport: str = "socketcan", timeout: float = 6.0,
        expect_sha4: str = None) -> int:
    print(f"[HIL] 监听 CAN={transport}:{can_channel} 的 0x150 版本帧 ...")

    cfg = load_config()
    parser = FrameParser(cfg)
    version_id = cfg.can_frame_id("version_broadcast")
    bitrate = cfg.can_bitrate()
    can = create_can_link(transport, can_channel, can_interface, bitrate=bitrate)
    sniffer = CanSniffer(can)

    expected = _expected_sha4(expect_sha4, cfg)

    failures = 0
    try:
        sniffer.start()
        frame = sniffer.wait_for(version_id, timeout=timeout)
        if frame is None:
            print(f"  ✗ {timeout}s 内未监听到 0x{version_id:X} 版本帧")
            return 1

        d = parser.parse(version_id, frame.data)
        print(f"  收到 0x{version_id:X}：{d}")
        # 断言字段合理性
        assertors.reset()
        assertors.check(d["major"] <= 99, "major 应在合理范围")
        assertors.check(d["minor"] <= 99, "minor 应在合理范围")
        assertors.check(d["patch"] <= 99, "patch 应在合理范围")
        assertors.check(d["dirty"] in (0, 1), "dirty 应为 0/1")
        assertors.check(len(d["sha4"]) == 4, "sha4 应为 4 字节 ASCII")
        # sha4 版本绑定（可选）：有期望值才比对，否则只提示
        if expected is not None:
            assertors.check_eq(d["sha4"], expected,
                               f"0x{version_id:X} 的 sha4 应与期望固件标识一致")
        else:
            print(f"  ⚠ 未配置期望 sha4（--expect-sha4 / hil_config.json.expected_version"
                  f" / MANIFEST.json），只做格式校验，未做版本绑定。"
                  f"当前 sha4={d.get('sha4')!r}")
        failures = assertors.report()

    finally:
        sniffer.stop()
        can.close()

    if failures == 0:
        print("  版本帧监听通过 ✓")
    return failures


def main(argv):
    if len(argv) < 1:
        print("用法: python -m hil.cases.version_frame <CAN通道> [CAN接口] [transport] [expect_sha4]")
        return 2
    can_channel = argv[0]
    can_interface = argv[1] if len(argv) > 1 else "socketcan"
    transport = argv[2] if len(argv) > 2 else "socketcan"
    expect_sha4 = argv[3] if len(argv) > 3 else None
    return run(can_channel, can_interface, transport, expect_sha4=expect_sha4)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
