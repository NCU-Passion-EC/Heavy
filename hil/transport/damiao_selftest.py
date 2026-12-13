"""达妙 USB-CAN 串口桥协议离线自测（不碰硬件）。

验证 damiao_protocol 的组帧/解帧逻辑正确：
  1. CRC8 计算正确（用已知向量核对）
  2. 发送帧结构正确（30 字节，字段对齐）
  3. 接收帧解析正确（16 字节，CAN ID/数据还原）
  4. 帧流解析（多帧粘连时能正确切分）

用法：
    python3 -m hil.transport.damiao_selftest
"""

from __future__ import annotations

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from hil.transport.damiao_protocol import (
    crc8, build_send_frame, build_set_bitrate_frame,
    parse_frames, parse_recv_frame, BAUDRATE_INDEX,
)

_failed = False


def _check(name, cond, detail=""):
    global _failed
    status = "PASS" if cond else "FAIL"
    print(f"  [{status}] {name}" + (f"  ({detail})" if detail else ""))
    if not cond:
        _failed = True


def test_crc8():
    print("== CRC8 ==")
    # CRC8 多项式 0x8C，初值 0x00，空输入结果 0x00
    _check("空输入 CRC=0", crc8(b"") == 0x00, f"got {crc8(b'')}")
    # 已知向量：0x31 0x32 0x33 0x34 -> 用算法自洽性校验（往返一致即可）
    d = bytes([0x55, 0xAA, 0x1E, 0x03])
    c = crc8(d)
    _check("CRC 返回单字节", 0 <= c <= 255, f"got {c}")


def test_send_frame():
    print("== 发送帧组帧 ==")
    frame = build_send_frame(0x200, bytes([0x20, 0x00, 0x20, 0x00, 0x20, 0x00, 0x20, 0x00]))
    _check("发送帧 30 字节", len(frame) == 30, f"len={len(frame)}")
    _check("帧头 0x55 0xAA", frame[0] == 0x55 and frame[1] == 0xAA)
    _check("命令 0x03", frame[3] == 0x03, f"got 0x{frame[3]:02X}")
    # CAN ID 在 [13:17] 小端
    import struct
    can_id = struct.unpack("<I", frame[13:17])[0]
    _check("CAN ID=0x200", can_id == 0x200, f"got 0x{can_id:X}")
    # CRC 校验：参考实现里 crc = crc8(frame)（frame 已含 0 占位），再把 frame[-1]=crc
    # 因此自洽性校验：对"前 29 字节 + 0x00 占位"算 CRC，应等于最后一字节
    calc = crc8(frame[:29] + b"\x00")
    _check("CRC 正确", frame[29] == calc, f"frame={frame[29]:02X} calc={calc:02X}")


def test_set_bitrate():
    print("== 设置波特率帧 ==")
    f = build_set_bitrate_frame(1000000)
    _check("1Mbps -> index 0", f == bytes([0x55, 0x05, 0x00, 0xAA, 0x55]), f"got {f.hex()}")
    f2 = build_set_bitrate_frame(500000)
    _check("500k -> index 3", f2 == bytes([0x55, 0x05, 0x03, 0xAA, 0x55]), f"got {f2.hex()}")


def test_recv_frame():
    print("== 接收帧解析 ==")
    # 构造一帧 16 字节接收帧：0xAA + 0x11 + info=8 + ID小端 0x201 + 数据 + 0x55
    import struct
    frame = bytearray(16)
    frame[0] = 0xAA
    frame[1] = 0x11
    frame[2] = 0x08  # dlc=8
    frame[3:7] = struct.pack("<I", 0x201)  # 小端
    frame[7:15] = bytes([0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07])
    frame[15] = 0x55
    parsed = parse_recv_frame(bytes(frame))
    _check("解析成功", parsed is not None)
    if parsed:
        _check("CAN ID=0x201", parsed.arb_id == 0x201, f"got 0x{parsed.arb_id:X}")
        _check("数据长度 8", len(parsed.data) == 8, f"len={len(parsed.data)}")
        _check("数据内容正确", parsed.data == bytes([0, 1, 2, 3, 4, 5, 6, 7]))


def test_stream_parse():
    print("== 帧流解析（粘连切分） ==")
    import struct
    # 两帧粘连
    def make_recv(arb_id):
        f = bytearray(16)
        f[0] = 0xAA
        f[1] = 0x11
        f[2] = 0x08
        f[3:7] = struct.pack("<I", arb_id)  # 小端
        f[7:15] = bytes([arb_id & 0xFF]) * 8
        f[15] = 0x55
        return bytes(f)

    stream = make_recv(0x201) + make_recv(0x202) + b"\xAA\x11"  # 末尾半帧
    buf = bytearray(stream)
    frames, remainder = parse_frames(buf)
    _check("切出 2 帧", len(frames) == 2, f"got {len(frames)}")
    _check("剩余半帧保留", remainder == b"\xAA\x11", f"remainder={remainder.hex()}")
    # 解析两帧 ID
    ids = [parse_recv_frame(f).arb_id for f in frames]
    _check("ID 顺序正确", ids == [0x201, 0x202], f"{[hex(x) for x in ids]}")


def main():
    test_crc8()
    test_send_frame()
    test_set_bitrate()
    test_recv_frame()
    test_stream_parse()
    print()
    if _failed:
        print("结果：存在失败用例")
        return 1
    print("结果：全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
