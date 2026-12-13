"""fake_motor 离线自测：验证物理模型 + 协议编解码的正确性。

不依赖任何真实硬件，纯 Python 即可运行：
    python3 -m hil.fake_motor.selftest
"""

from __future__ import annotations

import sys
import os

# 确保能以模块方式导入 hil 包
sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from hil.fake_motor.control import (
    decode_m3508_control, decode_m2006_control, decode_dm4310_control,
)
from hil.fake_motor.feedback import (
    encode_m3508_feedback, encode_dm4310_feedback,
)
from hil.fake_motor.model import M3508Model, DM4310Model
from hil.fake_motor.factory import build_gimbal_bus, build_chassis_bus
from hil.fake_motor.bus import MotorBus


def _check(name: str, cond: bool, detail: str = "") -> None:
    status = "PASS" if cond else "FAIL"
    print(f"  [{status}] {name}" + (f"  ({detail})" if detail else ""))
    if not cond:
        global _failed
        _failed = True


_failed = False


def test_control_decode():
    print("== 控制帧解码 ==")
    # M3508 电流控制：4 个 int16，i1=8192(10A) i2=-8192(-10A) i3=0 i4=0
    data = bytes([0x20, 0x00, 0xE0, 0x00, 0x00, 0x00, 0x00, 0x00])
    d = decode_m3508_control(data)
    _check("M3508 i1=10A", abs(d.currents[0] - 10.0) < 0.01, f"got {d.currents[0]:.3f}")
    _check("M3508 i2=-10A", abs(d.currents[1] + 10.0) < 0.01, f"got {d.currents[1]:.3f}")

    # DM4310 MIT：pos=0, vel=0, kp=0, kd=0, tor=+5.0
    # tor=5.0 -> float_to_uint(5, -10, 10, 12) = round((5+10)/20*4095) = round(3071.25)=3071=0xBFF
    from hil.fake_motor.control import _float_to_uint
    tor_tmp = _float_to_uint(5.0, -10.0, 10.0, 12)
    pos_tmp = _float_to_uint(0.0, -3.141592653589793, 3.141592653589793, 16)
    vel_tmp = _float_to_uint(0.0, -30.0, 30.0, 12)
    kp_tmp = _float_to_uint(0.0, 0.0, 500.0, 12)
    kd_tmp = _float_to_uint(0.0, 0.0, 5.0, 12)
    data = bytes([
        (pos_tmp >> 8) & 0xFF, pos_tmp & 0xFF,
        (vel_tmp >> 4) & 0xFF, ((vel_tmp & 0xF) << 4) | ((kp_tmp >> 8) & 0xF),
        kp_tmp & 0xFF,
        (kd_tmp >> 4) & 0xFF, ((kd_tmp & 0xF) << 4) | ((tor_tmp >> 8) & 0xF),
        tor_tmp & 0xFF,
    ])
    d = decode_dm4310_control(data)
    _check("DM4310 tor≈5.0", abs(d.tor - 5.0) < 0.1, f"got {d.tor:.3f}")


def test_feedback_encode():
    print("== 反馈帧编码 ==")
    m = M3508Model()
    # 步进多次让电流环达到稳态 10A
    for _ in range(50):
        m.set_current(10.0, 0.001)
    fb = encode_m3508_feedback(m, 0x01)
    _check("M3508 反馈帧 8 字节", len(fb) == 8, f"len={len(fb)}")
    # 电流 10A -> 10 * 16384/20 = 8192 = 0x2000
    cur = (fb[4] << 8) | fb[5]
    _check("M3508 反馈电流编码 0x2000", cur == 0x2000, f"got 0x{cur:04X}")

    d = DM4310Model()
    d.set_mit(0.0, 0.0, 0.0, 0.0, 3.0, 0.001)
    fb = encode_dm4310_feedback(d, 0x03)
    _check("DM4310 反馈帧 8 字节", len(fb) == 8)
    _check("DM4310 master_id=0x03", (fb[0] & 0x0F) == 0x03, f"got 0x{fb[0] & 0x0F:X}")


def test_physics():
    print("== 物理模型 ==")
    m = M3508Model()
    # 施加 10A 电流 100ms，转速应显著上升（正向）
    for _ in range(100):
        m.set_current(10.0, 0.001)
    _check("M3508 正电流 -> 正转速", m.speed_rpm > 0, f"speed={m.speed_rpm:.1f}rpm")
    # 施加 -10A 100ms，转速应回落甚至转负
    s_before = m.speed_rpm
    for _ in range(100):
        m.set_current(-10.0, 0.001)
    _check("M3508 负电流 -> 转速下降", m.speed_rpm < s_before, f"{s_before:.1f} -> {m.speed_rpm:.1f}")
    # 角度应累计增加（正转后）
    _check("M3508 角度累计", m.total_angle_rad() != 0.0, f"theta={m.total_angle_rad():.3f}rad")


def test_bus_routing():
    print("== MotorBus 路由 ==")
    bus = build_chassis_bus()
    # 底盘麦轮控制帧 0x200，4 个电流全 10A
    data = bytes([0x20, 0x00] * 4)
    feedbacks = bus.on_control_frame(0x200, data)
    _check("麦轮控制 -> 4 帧反馈", len(feedbacks) == 4, f"got {len(feedbacks)}")
    fb_ids = sorted(f[0] for f in feedbacks)
    _check("反馈 ID 0x201~0x204", fb_ids == [0x201, 0x202, 0x203, 0x204], f"{[hex(x) for x in fb_ids]}")

    # 云台 yaw DM4310 控制帧 0x003
    gbus = build_gimbal_bus()
    from hil.fake_motor.control import _float_to_uint
    tor_tmp = _float_to_uint(2.0, -10.0, 10.0, 12)
    pos_tmp = _float_to_uint(0.0, -3.141592653589793, 3.141592653589793, 16)
    data = bytes([
        (pos_tmp >> 8) & 0xFF, pos_tmp & 0xFF,
        0x00, 0x00, 0x00, 0x00,
        (tor_tmp >> 8) & 0x0F, tor_tmp & 0xFF,
    ])
    feedbacks = gbus.on_control_frame(0x003, data)
    _check("yaw 控制 -> 1 帧反馈", len(feedbacks) == 1, f"got {len(feedbacks)}")
    if feedbacks:
        _check("yaw 反馈 ID=0x013", feedbacks[0][0] == 0x013, f"got 0x{feedbacks[0][0]:X}")


def main():
    test_control_decode()
    test_feedback_encode()
    test_physics()
    test_bus_routing()
    print()
    if _failed:
        print("结果：存在失败用例")
        sys.exit(1)
    print("结果：全部通过")


if __name__ == "__main__":
    main()
