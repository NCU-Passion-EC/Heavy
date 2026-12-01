"""假电机 CAN 运行器 —— 把 MotorBus 接到真实 CAN 总线上。

作用：被测板（云台/底盘）向 CAN 发送电机控制帧，本运行器在 PC 端：
  1. 收到控制帧（CAN ID 匹配电机拓扑）-> 交给 MotorBus 步进电机模型
  2. 把 MotorBus 生成的反馈帧写回 CAN（反馈 ID = MasterID）

这样被测板就能在"没有真电机"的情况下跑通完整闭环。

用法（在 Code/Heavy 目录下）：
    # 云台假电机（监听 CAN1 控制帧 0x200/0x1FF/0x005 + CAN2 0x002/0x003/0x200）
    python3 -m hil.fake_motor.runner --board gimbal --can can0

    # 底盘假电机
    python3 -m hil.fake_motor.runner --board chassis --can can0

    # 整机（云台+底盘）
    python3 -m hil.fake_motor.runner --board full --can can0

    # 指定 CAN 接口与步进周期
    python3 -m hil.fake_motor.runner --board gimbal --can can0 --iface socketcan --period 0.001

注意：
  - 同一 CAN 总线上不能同时挂真电机和假电机（ID 冲突会导致反馈帧打架）。
  - 本运行器默认 receive_own_messages=True，会忽略自己发出的反馈帧，
    只把"来自被测板的控制帧"送入模型。
"""

from __future__ import annotations

import argparse
import sys
import threading
import time
from typing import Dict, List, Optional, Set

from .bus import MotorBus
from .factory import build_gimbal_bus, build_chassis_bus, build_full_bus


class FakeMotorRunner:
    """在 CAN 总线上运行假电机。"""

    def __init__(self, bus: MotorBus, can_channel: str, can_interface: str = "socketcan",
                 period: float = 0.001, link=None, transport: str = "socketcan"):
        self.bus = bus
        self.period = period
        # 允许注入 link（测试用），否则按 transport 类型打开真实 CAN
        if link is not None:
            self._link = link
        elif transport == "damiao":
            from ..transport.damiao_link import DamiaoCanLink
            # 达妙 USB-CAN：串口桥协议，channel 是串口设备名（/dev/ttyACM0）
            self._link = DamiaoCanLink(port=can_channel, bitrate=1000000)
        else:
            from ..transport.can_link import CanLink
            self._link = CanLink(channel=can_channel, interface=can_interface,
                                 bitrate=1000000, receive_own=True)
        # 控制帧 ID 集合（用于快速判断一帧是否是发给假电机的控制帧）
        self._control_ids: Set[int] = {spec.can_id for spec, _ in bus.models()}
        # 已回传的反馈帧 ID（用于日志统计）
        self._feedback_ids: Set[int] = set()
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._stats = {"control_rx": 0, "feedback_tx": 0}

    def start(self) -> None:
        self._running = True
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()
        print(f"[fake_motor] 启动：监听控制帧 {[hex(x) for x in sorted(self._control_ids)]}")

    def _loop(self) -> None:
        while self._running:
            frame = self._link.recv_frame(timeout=0.01)
            if frame is None:
                self._tick_models()
                continue
            if frame.arb_id not in self._control_ids:
                # 不是给假电机的控制帧（可能是 0x110 广播等），跳过
                continue
            self._stats["control_rx"] += 1
            feedbacks = self.bus.on_control_frame(frame.arb_id, frame.data)
            for fb_id, fb_data in feedbacks:
                self._link.send_frame(fb_id, fb_data)
                self._feedback_ids.add(fb_id)
                self._stats["feedback_tx"] += 1

    def _tick_models(self) -> None:
        """无控制帧时也推进模型（让转速/温度自然回稳）。"""
        # 直接空转步进所有电机（保持上一帧参考量）
        for spec, model in self.bus.models():
            if hasattr(model, "set_mit"):
                # DM4310：用当前 kp/kd/pos/vel 保持
                model.set_mit(model._pos_ref, model._vel_ref, model._kp, model._kd,
                              model.torque, self.period) if (model._kp or model._kd) \
                    else model.set_current(model.i_ref, self.period)
            else:
                model.set_current(model.i_ref, self.period)

    def stats(self) -> Dict[str, int]:
        return dict(self._stats)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None
        self._link.close()


def build_bus(board: str) -> MotorBus:
    if board == "gimbal":
        return build_gimbal_bus()
    if board == "chassis":
        return build_chassis_bus()
    if board == "full":
        return build_full_bus()
    raise ValueError(f"未知板类型：{board}（可选 gimbal/chassis/full）")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="假电机 CAN 运行器（方案 B 真机 HIL）")
    ap.add_argument("--board", default="gimbal", choices=["gimbal", "chassis", "full"],
                    help="被测板类型（决定电机拓扑）")
    ap.add_argument("--can", required=True,
                    help="CAN 通道（socketcan 填 can0/slcan0；达妙填 /dev/ttyACM0）")
    ap.add_argument("--iface", default="socketcan", help="CAN 接口类型（socketcan/slcan）")
    ap.add_argument("--transport", default="socketcan", choices=["socketcan", "damiao"],
                    help="CAN 传输后端：socketcan 或 damiao（达妙 USB-CAN 串口桥）")
    ap.add_argument("--period", type=float, default=0.001, help="模型步进周期（秒）")
    ap.add_argument("--duration", type=float, default=0.0,
                    help="运行 N 秒后自动退出（0=一直运行直到 Ctrl+C）")
    args = ap.parse_args(argv)

    bus = build_bus(args.board)
    print(f"[fake_motor] 板类型={args.board}，电机数={len(bus.models())}，传输={args.transport}")

    runner = FakeMotorRunner(bus, args.can, args.iface, args.period,
                             transport=args.transport)
    try:
        runner.start()
        start = time.time()
        while True:
            if args.duration > 0 and time.time() - start >= args.duration:
                break
            time.sleep(0.5)
            st = runner.stats()
            print(f"\r[fake_motor] 控制帧={st['control_rx']} 反馈帧={st['feedback_tx']}",
                  end="", flush=True)
    except KeyboardInterrupt:
        print("\n[fake_motor] 收到中断，退出")
    finally:
        runner.stop()

    st = runner.stats()
    print(f"\n[fake_motor] 结束：控制帧 {st['control_rx']}，反馈帧 {st['feedback_tx']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
