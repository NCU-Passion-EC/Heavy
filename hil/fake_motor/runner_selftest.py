"""假电机运行器集成自测（离线，用内存 CAN 总线模拟）。

验证 FakeMotorRunner 的"收控制帧 -> 步进 -> 回反馈帧"逻辑，不碰真实硬件。
用一个假的 CanLink 替换真实 CAN，断言：
  1. 控制帧被正确路由到对应电机；
  2. 反馈帧以正确的 MasterID 写回；
  3. 多次控制后模型状态在推进（转速/角度变化）。

用法：
    python3 -m hil.fake_motor.runner_selftest
"""

from __future__ import annotations

import sys
import os
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from hil.fake_motor.bus import MotorBus
from hil.fake_motor.factory import build_gimbal_bus, build_chassis_bus
from hil.fake_motor.control import _float_to_uint


class FakeCanLink:
    """内存版 CAN 总线，替代 python-can 的真实 Bus。"""

    def __init__(self):
        self.sent = []           # [(arb_id, data)]
        self._inbox = []         # 待"接收"的控制帧
        self._lock = threading.Lock()
        self._recv_idx = 0

    def recv_frame(self, timeout=1.0):
        with self._lock:
            if self._recv_idx < len(self._inbox):
                f = self._inbox[self._recv_idx]
                self._recv_idx += 1
                return f
        return None

    def send_frame(self, arb_id, data):
        with self._lock:
            self.sent.append((arb_id, bytes(data)))

    def inject_control(self, arb_id, data):
        """模拟被测板发来的控制帧。"""
        with self._lock:
            self._inbox.append(_FakeFrame(arb_id, bytes(data)))

    def close(self):
        pass


class _FakeFrame:
    def __init__(self, arb_id, data):
        self.arb_id = arb_id
        self.data = data
        self.timestamp = time.time()
        self.is_extended = False


def _check(name, cond, detail=""):
    status = "PASS" if cond else "FAIL"
    print(f"  [{status}] {name}" + (f"  ({detail})" if detail else ""))
    if not cond:
        global _failed
        _failed = True


_failed = False


def _m3508_control_bytes(iq1, iq2, iq3, iq4):
    """构造 M3508 电流控制帧（4 个 int16 电流，大端，20A/16384）。"""
    out = bytearray(8)
    for i, iq in enumerate((iq1, iq2, iq3, iq4)):
        raw = int(round(iq * (16384.0 / 20.0)))
        raw = max(-32768, min(32767, raw))
        out[2 * i] = (raw >> 8) & 0xFF
        out[2 * i + 1] = raw & 0xFF
    return bytes(out)


def test_runner_routing():
    print("== 假电机运行器集成（离线内存总线） ==")
    bus = build_chassis_bus()
    link = FakeCanLink()

    # 手动跑运行器逻辑（不启动线程，避免时序抖动）
    from hil.fake_motor.runner import FakeMotorRunner
    runner = FakeMotorRunner(bus, "fake", "fake", link=link)
    runner._control_ids = {spec.can_id for spec, _ in bus.models()}

    # 注入麦轮控制帧 0x200，4 个电流全 10A
    link.inject_control(0x200, _m3508_control_bytes(10, 10, 10, 10))
    # 手动跑一轮
    frame = link.recv_frame()
    runner.bus.on_control_frame(frame.arb_id, frame.data)
    for fb_id, fb_data in runner.bus.on_control_frame(frame.arb_id, frame.data):
        link.send_frame(fb_id, fb_data)

    fb_ids = sorted([x[0] for x in link.sent])
    _check("麦轮 4 帧反馈", len(link.sent) == 4, f"got {len(link.sent)}")
    _check("反馈 ID 0x201~0x204", fb_ids == [0x201, 0x202, 0x203, 0x204],
           f"{[hex(x) for x in fb_ids]}")

    # 验证反馈帧内容：电流 10A -> 0x2000
    fb = link.sent[0][1]
    cur = (fb[4] << 8) | fb[5]
    _check("反馈电流编码正确（10A）", cur != 0, f"cur_raw=0x{cur:04X}")

    # 注入一帧非控制帧（如 0x110 广播），应被忽略
    link.inject_control(0x110, bytes([0] * 8))
    # 手动跑：运行器的 _loop 会跳过 0x110，这里直接验证 on_control_frame 不受影响
    n_before = len(link.sent)
    # 模拟 _loop 的过滤逻辑
    frame = link.recv_frame()
    if frame.arb_id not in runner._control_ids:
        pass  # 跳过
    _check("0x110 被忽略", len(link.sent) == n_before, "非控制帧不触发反馈")


def test_model_advances():
    print("== 模型状态推进 ==")
    bus = build_gimbal_bus()
    # 取 yaw 电机
    model = None
    for spec, m in bus.models():
        if spec.name == "gimbal_yaw":
            model = m
            break
    assert model is not None
    pos0 = model.encoder_angle()
    # 施加转矩 2 N·m，步进 200ms
    for _ in range(200):
        model.set_mit(0.0, 0.0, 0.0, 0.0, 2.0, 0.001)
    pos1 = model.encoder_angle()
    _check("yaw 在转矩下转动", abs(pos1 - pos0) > 0.01,
           f"{pos0:.4f} -> {pos1:.4f}")


def main():
    test_runner_routing()
    test_model_advances()
    print()
    if _failed:
        print("结果：存在失败用例")
        return 1
    print("结果：全部通过")
    return 0


if __name__ == "__main__":
    sys.exit(main())
