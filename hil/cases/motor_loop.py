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
from ..fake_motor.runner import build_bus, FakeMotorRunner

# 电机控制帧 ID（按板类型）
CONTROL_IDS = {
    "gimbal": {0x200, 0x1FF, 0x002, 0x003, 0x005},
    "chassis": {0x200, 0x00A, 0x00B},
    "full": {0x200, 0x1FF, 0x002, 0x003, 0x005, 0x00A, 0x00B},
}

# 电机反馈帧 ID（按板类型）：与 CONTROL_IDS 严格分离，避免"控制帧也算反馈"的假阳性。
# 大疆电机反馈 = MasterID（0x201~0x208）；达妙电机反馈 = MasterID 低 8 位
# （yaw=0x013 / pitch=0x015 / dial=0x006 / 升降=0x06A / 0x06B）。
FEEDBACK_IDS = {
    "gimbal": {0x201, 0x202, 0x203, 0x204, 0x206, 0x207, 0x208, 0x013, 0x015, 0x006},
    "chassis": {0x201, 0x202, 0x203, 0x204, 0x06A, 0x06B},
    "full": {0x201, 0x202, 0x203, 0x204, 0x206, 0x207, 0x208,
             0x013, 0x015, 0x006, 0x06A, 0x06B},
}


def run(uart_port: str, can_channel: str, can_interface: str = "socketcan",
        transport: str = "socketcan", board: str = "gimbal",
        duration: float = 3.0) -> int:
    print(f"[HIL] 端到端电机闭环：串口={uart_port} CAN={transport}:{can_channel} 板={board}")

    uart = UartLink(port=uart_port, baudrate=921600)
    can = create_can_link(transport, can_channel, can_interface, bitrate=1000000)
    injector = RemoteInjector(uart)
    sniffer = CanSniffer(can)

    # 假电机运行器（后台线程）：与 sniffer 用同一 transport
    bus = build_bus(board)
    motor = FakeMotorRunner(bus, can_channel, can_interface, transport=transport)

    failures = 0
    try:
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
            if arb_id in CONTROL_IDS[board]:
                control_count += len(frames)
                control_ids_seen.add(arb_id)
            # 反馈帧：仅按 FEEDBACK_IDS[board] 白名单判定（大疆 MasterID / 达妙 MasterID 低 8 位）
            if arb_id in FEEDBACK_IDS[board]:
                feedback_count += len(frames)
                feedback_ids_seen.add(arb_id)

        print(f"  观察到的控制帧：{control_count} 帧（ID {[hex(x) for x in sorted(control_ids_seen)]}）")
        print(f"  观察到的反馈帧：{feedback_count} 帧（ID {[hex(x) for x in sorted(feedback_ids_seen)]}）")

        assertors.reset()
        assertors.check(control_count > 0, "应观察到被测板发出的电机控制帧")
        assertors.check(feedback_count > 0, "应观察到假电机回传的反馈帧")
        failures = assertors.report()

        # 打印假电机运行器的统计
        st = motor.stats()
        print(f"  假电机运行器：控制帧收 {st['control_rx']}，反馈帧发 {st['feedback_tx']}")

    finally:
        motor.stop()
        sniffer.stop()
        can.close()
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
