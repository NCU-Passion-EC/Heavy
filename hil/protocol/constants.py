"""协议常量：板间通信 CAN 帧 ID 与字节布局（与三仓 communication.h 一致）。

只放 HIL 测试要用的部分，避免与固件头重复维护一份大的协议表。
"""
# CAN 帧 ID（板间通信总线）
REMOTE_DATA_ID = 0x110   # 云台 -> 底盘/机械臂：遥控数据
UI_DATA_ID = 0x120       # 云台 -> 底盘：发射状态
REFEREE_DATA_ID = 0x130  # 底盘 -> 云台：裁判系统摘要
CUSTOM_DATA_ID = 0x140   # 云台 -> 机械臂：关节目标角
VERSION_DATA_ID = 0x150  # 云台：固件版本号（1Hz）

# mode_selection 取值（remote_data.h 的 *BUTTON_PRESS）
LEFT_BUTTON_PRESS = 0
RIGHT_BUTTON_PRESS = 1
PAUSE_BUTTON_PRESS = 2
TRIGGER_BUTTON_PRESS = 4

# 板子内部 Mode 枚举（mode_manager.h）
STOP_MODE = 0
INIT_MODE = 1
FOLLOW_MODE = 2
SEPARATION_MODE = 3
TAKEHEAD_MODE = 4
AUTO_AIM_ARMOR_MODE = 5


def decode_remote_broadcast(data: bytes):
    """解析 0x110 遥控广播帧的 8 字节，返回 dict。

    布局（对照 Gimbal_Remote_Data_Send）：
      [0..1] key 位图（大端）
      [2..3] ch2（大端）
      [4..5] ch3（大端）
      [6]    低 4 位 mode_selection，高 4 位 switch_toggle
      [7]    云台链路在线位图
    """
    return {
        "key": (data[0] << 8) | data[1],
        "ch2": (data[2] << 8) | data[3],
        "ch3": (data[4] << 8) | data[5],
        "mode_selection": data[6] & 0x0F,
        "switch_toggle": (data[6] >> 4) & 0x0F,
        "status_flags": data[7],
    }
