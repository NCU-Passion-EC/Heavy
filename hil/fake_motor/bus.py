"""MotorBus —— 假电机的"CAN 总线引擎"。

职责：
1. 按 CAN ID 路由：控制帧 ID -> 对应电机组；反馈帧 ID = 控制组基址 + MasterID。
2. 每收到一帧控制帧，解码 -> 驱动对应电机模型步进 -> 组出反馈帧。
3. 维护所有电机实例与配置，供离线仿真与真机 HIL 共用。

拓扑（与固件 motor_config.h 完全一致）：

云台 Gimbal：
  控制帧 CAN2: yaw=0x003(DM4310), dial=0x002(DM4310)
  控制帧 CAN1: pitch=0x005(DM4310), 摩擦一级=0x200(M3508x3), 摩擦二级=0x1FF(M3508x3)
  控制帧 CAN2: 取头=0x200(M2006x2 导轨/夹爪)
底盘 Chassis：
  控制帧 CAN1: 麦轮=0x200(M3508x4)
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

from .model import M3508Model, M2006Model, DM4310Model, MotorModel
from .control import decode_m3508_control, decode_m2006_control, decode_dm4310_control
from .feedback import encode_m3508_feedback, encode_m2006_feedback, encode_dm4310_feedback


@dataclass
class MotorSpec:
    """一台电机的注册信息。"""

    kind: str            # "m3508" | "m2006" | "dm4310"
    can_id: int          # 控制帧 CAN ID（电机组基址）
    master_id: int       # 反馈帧 ID（= 基址 + master_id，DM 电机则 master_id 直接是反馈 ID 低8位）
    slot: int = 0        # 在本组控制帧 4 个槽位中的序号（0~3）
    name: str = ""


class MotorBus:
    """假电机总线。"""

    def __init__(self) -> None:
        self._motors: Dict[int, Tuple[MotorSpec, object]] = {}  # key = master_id 反馈 ID
        self._models: List[Tuple[MotorSpec, object]] = []
        self.dt: float = 1e-3  # 默认 1ms 步进
        self.frame_count: int = 0

    # —— 注册 ——
    def add_m3508(self, can_id: int, master_id: int, slot: int, name: str = "") -> None:
        spec = MotorSpec("m3508", can_id, master_id, slot, name)
        model = M3508Model()
        self._register(spec, model)

    def add_m2006(self, can_id: int, master_id: int, slot: int, name: str = "") -> None:
        spec = MotorSpec("m2006", can_id, master_id, slot, name)
        model = M2006Model()
        self._register(spec, model)

    def add_dm4310(self, can_id: int, master_id: int, name: str = "") -> None:
        # DM4310 控制帧是单电机一帧，反馈 ID 直接 = master_id（低 8 位）
        spec = MotorSpec("dm4310", can_id, master_id, 0, name)
        model = DM4310Model()
        self._register(spec, model)

    def _register(self, spec: MotorSpec, model) -> None:
        # 反馈帧 ID 统一用 master_id（大疆电机反馈 ID = MasterID，达妙反馈 ID = MasterID 低 8 位）
        key = spec.master_id
        self._motors[key] = (spec, model)
        self._models.append((spec, model))

    # —— 路由与步进 ——
    def on_control_frame(self, can_id: int, data: bytes) -> List[Tuple[int, bytes]]:
        """处理一帧控制帧，返回应回传的反馈帧列表 [(反馈帧 CAN ID, 8 字节数据)]。"""
        out: List[Tuple[int, bytes]] = []
        matched = [m for m in self._models if m[0].can_id == can_id]

        if not matched:
            return out

        # 按电机类型分派
        first = matched[0][0]
        if first.kind in ("m3508", "m2006"):
            dec = decode_m3508_control(data) if first.kind == "m3508" else decode_m2006_control(data)
            for spec, model in matched:
                cur = dec.currents[spec.slot] if spec.slot < len(dec.currents) else 0.0
                model.set_current(cur, self.dt)
                # 反馈帧 ID 就是 MasterID 本身（固件 bsp_can.c 里直接 match StdId）
                fb_id = spec.master_id
                enc = encode_m3508_feedback if spec.kind == "m3508" else encode_m2006_feedback
                out.append((fb_id, enc(model, spec.master_id)))
        elif first.kind == "dm4310":
            dec = decode_dm4310_control(data)
            for spec, model in matched:
                model.set_mit(dec.pos, dec.vel, dec.kp, dec.kd, dec.tor, self.dt)
                out.append((spec.master_id, encode_dm4310_feedback(model, spec.master_id)))

        self.frame_count += 1
        return out

    def on_control_frame_dm(self, can_id: int, data: bytes) -> List[Tuple[int, bytes]]:
        """兼容入口：DM4310 单独控制帧（单电机一帧）。"""
        return self.on_control_frame(can_id, data)

    # —— 查询 ——
    def get_model(self, master_id: int) -> Optional[object]:
        entry = self._motors.get(master_id)
        return entry[1] if entry else None

    def models(self) -> List[Tuple[MotorSpec, object]]:
        return list(self._models)

    def step(self, dt: Optional[float] = None) -> None:
        """空转步进所有电机（无控制帧时也推进物理状态，例如摩擦/温度回稳）。"""
        if dt is not None:
            self.dt = dt
        for spec, model in self._models:
            # 无新指令时保持当前参考电流继续积分
            if isinstance(model, DM4310Model):
                model.set_mit(model._pos_ref, model._vel_ref, model._kp, model._kd, 0.0, self.dt) \
                    if model._kp or model._kd else model.set_current(model.i_ref, self.dt)
            else:
                model.set_current(model.i_ref, self.dt)
