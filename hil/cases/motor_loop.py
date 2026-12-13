"""端到端真机 HIL：遥控注入 → 被测板驱动电机 → 假电机回传反馈（闭环）。

这是方案 B 的完整闭环用例。需要同时具备：
  - UART：VT13 遥控串口（云台 huart1，PB7=RX/PA9=TX，921600）
  - CAN：板间/电机 CAN 总线（假电机与真板同挂一条总线）

流程：
  1. 后台启动假电机运行器（监听 CAN 上的电机控制帧，回传反馈帧）；
  2. 通过 UART 注入遥控帧（如拨到跟随模式、推摇杆）；
  3. 监听 CAN：应能同时观察到
     a) 被测板发出的电机控制帧（0x200 组 / 0x002/0x003/0x005 等）
     b) 假电机回传的反馈帧（0x201~0x204 / 0x013/0x015/0x006 等）
  4. 断言：控制帧与反馈帧都在流动，说明"板 → 假电机 → 板"闭环已打通。

用法（在 Code/Heavy 目录下）：
    python3 -m hil.cases.motor_loop <串口> <CAN通道> [CAN接口] [板类型]

示例：
    python3 -m hil.cases.motor_loop /dev/ttyUSB0 can0 socketcan gimbal

注意：
  - 假电机运行器默认监听 gimbal 拓扑；若要测底盘，板类型传 chassis。
  - 同一 CAN 总线上不要同时接真电机（ID 冲突）。
"""

import sys
import time

from ..transport import UartLink, create_can_link
from ..inject.remote_injector import RemoteInjector
from ..monitor.can_sniffer import CanSniffer
from ..monitor import assertors
from ..protocol.config import load_config
from ..fake_motor.runner import build_bus, FakeMotorRunner


def _derive_ids(bus):
    """从 MotorBus 拓扑推导控制帧 ID 集与反馈帧 ID 集。

    电机拓扑只在 fake_motor/factory.py 定义一次，这里不维护硬编码副本：
      - 控制帧 ID = MotorSpec.can_id
      - 反馈帧 ID = MotorSpec.master_id（大疆 MasterID / 达妙 MasterID 低 8 位）

    两者严格分离，避免"控制帧也算反馈"的假阳性。
    """
    control_ids = set()
    feedback_ids = set()
    for spec, _model in bus.models():
        control_ids.add(spec.can_id)
        feedback_ids.add(spec.master_id)
    return control_ids, feedback_ids


def run(uart_port: str, can_channel: str, can_interface: str = "socketcan",
        transport: str = "socketcan", board: str = "gimbal",
        duration: float = 3.0) -> int:
    cfg = load_config()
    baudrate = cfg.remote_baudrate()
    bitrate = cfg.can_bitrate()
    print(f"[HIL] 端到端电机闭环：串口={uart_port}@{baudrate} "
          f"CAN={transport}:{can_channel}@{bitrate} 板={board}")

    uart = UartLink(port=uart_port, baudrate=baudrate)
    injector = RemoteInjector(uart)

    # 达妙 USB-CAN 是独占串口，sniffer 和假电机 runner 不能各开一个串口句柄
    # （会抢帧）。这里用 FanoutCanLink 单点接收、多路广播，两个消费者共享
    # 同一份帧流。socketcan 场景下同样成立，等价于各开各的但更省。
    from ..transport.fanout import FanoutCanLink
    hub = FanoutCanLink(transport, can_channel, can_interface, bitrate=bitrate)
    sniffer = CanSniffer(hub.subscribe())

    # 假电机运行器（后台线程）：与 sniffer 共享同一 hub 的帧流
    bus = build_bus(board)
    motor = FakeMotorRunner(bus, can_channel, can_interface, transport=transport,
                            link=hub.subscribe())

    # 从电机拓扑推导控制/反馈 ID（单一真相，不在 case 里硬编码）
    control_ids, feedback_ids = _derive_ids(bus)

    failures = 0
    try:
        hub.start()
        sniffer.start()
        motor.start()

        print(f"[HIL] 注入遥控（跟随模式 + 推摇杆），持续 {duration}s ...")
        # 跟随模式 + 右摇杆（ch3）推到某个值，让云台/底盘产生控制输出
        injector.hold(duration, switch_toggle=2, ch2=1500, ch3=1500,
                      pause_button=0, left_button=0, right_button=0)

        # 统计这段时间内观察到的控制帧与反馈帧
        control_count = 0
        feedback_count = 0
        control_ids_seen = set()
        feedback_ids_seen = set()
        for arb_id, frames in sniffer.all_frames_by_id().items():
            if arb_id in control_ids:
                control_count += len(frames)
                control_ids_seen.add(arb_id)
            if arb_id in feedback_ids:
                feedback_count += len(frames)
                feedback_ids_seen.add(arb_id)

        print(f"  观察到的控制帧：{control_count} 帧（ID {[hex(x) for x in sorted(control_ids_seen)]}）")

        # 反馈帧判定按 transport 区分：
        #  - socketcan：内核态、receive_own 生效，sniffer 能看到假电机发的反馈帧，
        #    直接数 sniffer 里的反馈帧即可。
        #  - damiao：达妙串口桥不回环自己发出的帧（没有 receive_own），sniffer
        #    永远看不到反馈帧。此时闭环判据改为「runner 是否成功发出反馈帧」，
        #    由 FakeMotorRunner 的 feedback_tx 计数给出。
        st = motor.stats()
        if transport == "damiao":
            feedback_count = st["feedback_tx"]
            print(f"  假电机发出的反馈帧：{feedback_count} 帧（达妙桥不回环，看发送侧计数）")
        else:
            print(f"  观察到的反馈帧：{feedback_count} 帧（ID {[hex(x) for x in sorted(feedback_ids_seen)]}）")

        assertors.reset()
        assertors.check(control_count > 0, "应观察到被测板发出的电机控制帧")
        assertors.check(feedback_count > 0, "应观察到假电机回传的反馈帧")
        failures = assertors.report()

        # 打印假电机运行器的统计
        print(f"  假电机运行器：控制帧收 {st['control_rx']}，反馈帧发 {st['feedback_tx']}")

    finally:
        motor.stop()
        sniffer.stop()
        hub.close()
        uart.close()

    if failures == 0:
        print("[HIL] ✓ 端到端闭环打通：遥控 → 板 → 假电机 → 板")
    else:
        print(f"[HIL] ✗ {failures} 处失败")
    return failures


def main(argv):
    if len(argv) < 2:
        print("用法: python -m hil.cases.motor_loop <串口> <CAN通道> [CAN接口] [transport] [板类型]")
        return 2
    uart_port = argv[0]
    can_channel = argv[1]
    can_interface = argv[2] if len(argv) > 2 else "socketcan"
    transport = argv[3] if len(argv) > 3 else "socketcan"
    board = argv[4] if len(argv) > 4 else "gimbal"
    return run(uart_port, can_channel, can_interface, transport, board)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
