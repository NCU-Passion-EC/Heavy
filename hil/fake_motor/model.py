"""电机物理模型。

用一个统一的连续时间模型近似三种电机（M3508 / M2006 / DM4310）的动力学，
差异只体现在参数表上。模型是"假电机"的核心，输入是控制量（电流或转矩），
输出是角速度、角位置、温度等状态，供反馈帧编码使用。

模型假设（简化，但足以让 PID 闭环收敛）：
- 电流环是一阶滞后：给定电流 i_ref -> 实际电流 i_act，时间常数 tau_i。
- 转矩 = 电流 x 转矩常数 kt（转子侧）。
- 转子动力学：J * dw/dt = torque - b * w - sign(w) * T_friction。
- 角位置 = 角速度积分；机械角编码器 = 位置 mod 一圈（8192 码值或 2*pi）。
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class MotorParams:
    """一套电机的物理与协议参数（与固件 motor_config / 各 motor .h 对齐）。"""

    name: str = "motor"
    # —— 物理参数（转子侧） ——
    kt: float = 0.02          # 转矩常数 N·m/A（转子）
    j_rotor: float = 1e-6     # 转子转动惯量 kg·m^2
    b_viscous: float = 1e-6   # 粘滞阻尼 N·m/(rad/s)
    t_friction: float = 0.0   # 库仑摩擦（堵转）转矩 N·m
    tau_i: float = 0.5e-3     # 电流环时间常数 s
    reduction: float = 1.0    # 减速比（输出轴 = 转子 / reduction）
    # —— 电流量程 ——
    i_max: float = 20.0       # 最大电流 A（M3508 为 20A）
    # —— 编码器量程（反馈帧用什么量程就用什么） ——
    encoder_mode: str = "8192"   # "8192"（大疆）或 "rad"（达妙）
    max_speed_rpm: float = 12000.0  # 转子最高转速（仅用于观测/提示）


class MotorModel:
    """单台电机的一阶电流环 + 刚体转子模型。"""

    def __init__(self, params: MotorParams) -> None:
        self.p = params
        # 状态
        self.i_ref: float = 0.0     # 参考电流 A
        self.i_act: float = 0.0     # 实际电流 A
        self.w: float = 0.0         # 转子角速度 rad/s
        self.theta: float = 0.0     # 转子累计角位置 rad（无界，用于算圈数）
        self.temperature: float = 30.0  # 温度 °C
        self.torque: float = 0.0    # 当前输出转矩 N·m（转子侧）
        # DM4310 专用：使能标志
        self.enabled: bool = True

    def set_current(self, i_ref: float, dt: float) -> None:
        """给定参考电流（A），步进 dt 秒。"""
        self.i_ref = max(-self.p.i_max, min(self.p.i_max, i_ref))
        # 一阶电流环
        alpha = 1.0 - math.exp(-dt / self.p.tau_i) if self.p.tau_i > 0 else 1.0
        self.i_act += (self.i_ref - self.i_act) * alpha
        self._integrate(dt)

    def set_torque(self, torque_ref: float, dt: float) -> None:
        """直接给定转矩（N·m，转子侧），步进 dt 秒。"""
        i_ref = torque_ref / self.p.kt if self.p.kt != 0 else 0.0
        self.set_current(i_ref, dt)

    def _integrate(self, dt: float) -> None:
        """转子动力学积分。"""
        self.torque = self.i_act * self.p.kt
        # 库仑摩擦
        if self.w > 1e-9:
            fric = self.p.t_friction
        elif self.w < -1e-9:
            fric = -self.p.t_friction
        else:
            # 静止：摩擦转矩抵消驱动转矩，直到驱动超过库仑摩擦
            drive = self.torque
            if abs(drive) > self.p.t_friction:
                fric = math.copysign(self.p.t_friction, drive)
            else:
                fric = drive  # 正好抵消，保持静止
        net = self.torque - self.p.b_viscous * self.w - fric
        dw = net / self.p.j_rotor * dt
        self.w += dw
        # 转速限幅：真实电机有反电动势/最高转速上限
        w_max = self.p.max_speed_rpm * 2.0 * math.pi / 60.0
        if self.w > w_max:
            self.w = w_max
        elif self.w < -w_max:
            self.w = -w_max
        self.theta += self.w * dt
        # 温度随电流发热缓慢上升，空载时缓慢回落
        self.temperature += (abs(self.i_act) * 0.15 - (self.temperature - 30.0) * 0.01) * dt

    # —— 供反馈编码用的观测值 ——
    @property
    def speed_rpm(self) -> float:
        return self.w * 60.0 / (2.0 * math.pi)

    @property
    def output_speed_rpm(self) -> float:
        return self.speed_rpm / self.p.reduction

    def encoder_angle(self) -> float:
        """机械角编码器原始值。"""
        if self.p.encoder_mode == "rad":
            # 达妙：Pos 为 -PI ~ PI
            return (self.theta % (2.0 * math.pi) + math.pi) % (2.0 * math.pi) - math.pi
        # 大疆：0 ~ 8191
        return self.theta % 8192.0

    def total_angle_rad(self) -> float:
        """累计总角度 rad（无界）。"""
        return self.theta

    def output_angle_rad(self) -> float:
        return self.theta / self.p.reduction


@dataclass
class M3508Model:
    """M3508 减速电机（摩擦轮 / 麦轮）。"""

    params: MotorParams = field(default_factory=lambda: MotorParams(
        name="M3508",
        # 转子惯量 ~1.5e-5，粘滞阻尼调到能让 20A 稳态转速落在 ~10000rpm 量级
        kt=0.02, j_rotor=1.5e-5, b_viscous=2e-4, t_friction=0.05,
        tau_i=0.5e-3, reduction=3591.0 / 187.0, i_max=20.0,
        encoder_mode="8192", max_speed_rpm=12000.0,
    ))
    _model: MotorModel = field(init=False)

    def __post_init__(self):
        self._model = MotorModel(self.params)

    def __getattr__(self, name):
        return getattr(self._model, name)


@dataclass
class M2006Model:
    """M2006 减速电机（取头导轨 / 夹爪）。"""

    params: MotorParams = field(default_factory=lambda: MotorParams(
        name="M2006",
        kt=0.005, j_rotor=3e-6, b_viscous=4e-5, t_friction=0.02,
        tau_i=0.5e-3, reduction=36.1, i_max=10.0,
        encoder_mode="8192", max_speed_rpm=30000.0,
    ))
    _model: MotorModel = field(init=False)

    def __post_init__(self):
        self._model = MotorModel(self.params)

    def __getattr__(self, name):
        return getattr(self._model, name)


@dataclass
class DM4310Model:
    """达妙 DM4310 关节电机（yaw / pitch / dial）。

    达妙电机带大减速比齿轮箱，输出轴惯量远大于转子，这里直接用"输出轴等效"
    参数建模，使 1 N·m 级转矩只能产生个位数 rad/s 量级的角速度（贴近真实关节）。
    """

    params: MotorParams = field(default_factory=lambda: MotorParams(
        name="DM4310",
        kt=0.1, j_rotor=2e-3, b_viscous=2e-2, t_friction=0.05,
        tau_i=0.3e-3, reduction=1.0, i_max=10.0,
        encoder_mode="rad", max_speed_rpm=300.0,
    ))
    _model: MotorModel = field(init=False)
    # DM4310 MIT 模式的 kp / kd 输出项
    _kp: float = 0.0
    _kd: float = 0.0
    _pos_ref: float = 0.0
    _vel_ref: float = 0.0

    def __post_init__(self):
        self._model = MotorModel(self.params)

    def set_mit(self, pos: float, vel: float, kp: float, kd: float, tor: float, dt: float) -> None:
        """MIT 模式：tor_out = tor + kp*(pos - pos_now) + kd*(vel - vel_now)。

        在真机上这是电机内部闭环；这里把 kp/kd 项折算成等效电流前馈，
        使假电机也能对"位置/速度跟随"做出响应，便于验证上层 PID。
        """
        self._kp, self._kd = kp, kd
        self._pos_ref, self._vel_ref = pos, vel
        pos_now = self.encoder_angle()
        vel_now = self._model.w
        # 位置误差折回 [-pi, pi]，避免跨圈跳变
        err = pos - pos_now
        while err > math.pi:
            err -= 2.0 * math.pi
        while err < -math.pi:
            err += 2.0 * math.pi
        torque_extra = kp * err + kd * (vel - vel_now)
        torque_ref = tor + torque_extra
        self._model.set_torque(torque_ref, dt)

    def __getattr__(self, name):
        return getattr(self._model, name)
