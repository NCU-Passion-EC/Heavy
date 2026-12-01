"""假电机闭环演示：用 PC 上的 PID 直接控制假电机，验证模型可用于闭环。

这是方案 B 的核心价值验证：不接真电机、不接被测板，
在纯 Python 里跑通"PID 输出电流 -> 假电机动力学 -> 反馈帧 -> PID 读取反馈"的完整闭环。

用法：
    python3 -m hil.fake_motor.demo
"""

from __future__ import annotations

import sys
import os

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

from hil.fake_motor.factory import build_gimbal_bus
from hil.fake_motor.control import _float_to_uint
from hil.fake_motor.feedback import encode_m3508_feedback
from hil.fake_motor.model import MotorModel


class SimplePid:
    def __init__(self, kp: float, ki: float, kd: float) -> None:
        self.kp, self.ki, self.kd = kp, ki, kd
        self.integral = 0.0
        self.last_err = 0.0

    def update(self, err: float, dt: float) -> float:
        self.integral += err * dt
        d = (err - self.last_err) / dt if dt > 0 else 0.0
        self.last_err = err
        return self.kp * err + self.ki * self.integral + self.kd * d


def _read_speed_from_feedback(model: MotorModel) -> float:
    """从假电机的反馈帧里"读"转速（rpm），模拟被测板读 M3508_Conversion 后的 speed_rpm。"""
    fb = encode_m3508_feedback(model, 0x01)
    raw = (fb[2] << 8) | fb[3]
    if raw & 0x8000:
        raw -= 0x10000
    return float(raw)


def demo_speed_loop():
    """摩擦轮恒速闭环：目标 4420 rpm（固件 FRICTION_SPEED_DEFAULT）。"""
    print("== 演示 1：摩擦轮恒速闭环（目标 4420 rpm） ==")
    bus = build_gimbal_bus()
    # 取摩擦轮 M1（feedback master_id=0x203, 控制槽位 2）
    spec, model = None, None
    for s, m in bus.models():
        if s.name == "friction_m1":
            spec, model = s, m
            break
    assert model is not None

    pid = SimplePid(kp=2.0, ki=0.5, kd=0.0)
    dt = 0.001
    target = 4420.0
    steps = 2000  # 2 秒

    # 通过控制帧槽位 2 施加电流。M3508 电流映射 20A/16384
    for i in range(steps):
        speed = _read_speed_from_feedback(model)
        err = target - speed
        iq = pid.update(err, dt)
        # 限制电流 ±10A
        iq = max(-10.0, min(10.0, iq))
        model.set_current(iq, dt)
        if i % 400 == 0:
            print(f"  t={i*dt:.2f}s  speed={speed:7.1f}rpm  iq={iq:6.2f}A  err={err:7.1f}")

    final = _read_speed_from_feedback(model)
    print(f"  最终转速 {final:.1f} rpm（目标 4420）")
    ok = abs(final - target) / target < 0.05
    print(f"  [{'PASS' if ok else 'FAIL'}] 稳态误差 {abs(final-target):.1f} rpm")
    return ok


def demo_position_loop():
    """DM4310 位置闭环：yaw 轴转到 0.5 rad（模拟云台指向目标）。"""
    print("\n== 演示 2：DM4310 yaw 位置闭环（目标 0.5 rad） ==")
    bus = build_gimbal_bus()
    spec, model = None, None
    for s, m in bus.models():
        if s.name == "gimbal_yaw":
            spec, model = s, m
            break
    assert model is not None

    pid = SimplePid(kp=3.0, ki=0.0, kd=0.1)
    dt = 0.001
    target = 0.5
    steps = 3000  # 3 秒

    for i in range(steps):
        pos = model.encoder_angle()
        # 处理 -pi/pi 跨圈
        err = target - pos
        while err > 3.14159:
            err -= 6.28318
        while err < -3.14159:
            err += 6.28318
        tor = pid.update(err, dt)
        tor = max(-5.0, min(5.0, tor))
        model.set_mit(target, 0.0, 0.0, 0.0, tor, dt)
        if i % 600 == 0:
            print(f"  t={i*dt:.2f}s  pos={pos:6.3f}rad  tor={tor:6.2f}N·m  err={err:6.3f}")

    final = model.encoder_angle()
    err = abs(target - final)
    while err > 3.14159:
        err = abs(6.28318 - err)
    print(f"  最终位置 {final:.3f} rad（目标 0.5）")
    ok = err < 0.02
    print(f"  [{'PASS' if ok else 'FAIL'}] 稳态误差 {err:.4f} rad")
    return ok


def main():
    ok1 = demo_speed_loop()
    ok2 = demo_position_loop()
    print()
    if ok1 and ok2:
        print("结果：假电机可完成速度闭环与位置闭环，方案 B 模型有效")
        return 0
    print("结果：存在未收敛的闭环")
    return 1


if __name__ == "__main__":
    sys.exit(main())
