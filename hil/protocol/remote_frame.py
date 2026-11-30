"""VT13 遥控帧组帧器。

与 libs/rm-common/protocol/Src/remote_data.c 的 VT13_DecodeRemoteFrame
严格互逆。帧结构：

    0xA9 0x53 | 载荷 17 字节 | CRC16 2 字节（低字节在前）  = 21 字节

载荷布局（payload[0..18]，其中 [17..18] 是 CRC16）：

    [0..5]   ch0~ch3 各 11 bit + 按钮（位压缩，见下）
    [6..7]   右上按钮 / 拨轮 11bit / 扳机
    [8..13]  鼠标 x/y/z 各 int16 小端
    [14]     鼠标左/右/中键
    [15..16] 键盘 16 位位图（小端）

11 bit 摇杆位压缩（逆解码）：
    ch0 = (p0 | p1<<8) & 0x7FF
    ch1 = ((p1>>3) | p2<<5) & 0x7FF
    ch2 = ((p2>>6) | p3<<2 | p4<<10) & 0x7FF
    ch3 = ((p4>>1) | p5<<7) & 0x7FF
"""

from .crc import append_crc16

# 帧头
HEAD0 = 0xA9
HEAD1 = 0x53

# 摇杆中值（死区中心）与量程，与固件一致
CH_MIDDLE = 1024
CH_RANGE = 660  # 归一化 /660

# 键盘位图（KEY_PRESSED_OFFSET_* 的低 16 位里，这里只关心低位字节对应的键）
# 参考 remote_data.h 的 KEY_PRESSED_OFFSET_* 宏。常用键：
KEY_W = 0x0001
KEY_S = 0x0002
KEY_A = 0x0004
KEY_D = 0x0008
KEY_SHIFT = 0x0010
KEY_CTRL = 0x0020
KEY_Q = 0x0040
KEY_E = 0x0080
KEY_R = 0x0100
KEY_F = 0x0200
KEY_G = 0x0400
KEY_Z = 0x0800
KEY_X = 0x1000
KEY_C = 0x2000
KEY_V = 0x4000
KEY_B = 0x8000


def _pack_ch(ch0: int, ch1: int, ch2: int, ch3: int) -> bytes:
    """把 4 个 11bit 摇杆通道压进 6 字节 payload[0..5]。

    严格对照 remote_data.c 的解码位布局（逆运算）：
        ch0 = (p0 | p1<<8) & 0x7FF            -> ch0 低 8 位在 p0，高 3 位在 p1[0..2]
        ch1 = ((p1>>3) | p2<<5) & 0x7FF       -> ch1 低 5 位在 p1[3..7]，高 6 位在 p2[0..5]
        ch2 = ((p2>>6) | p3<<2 | p4<<10) & 0x7FF -> ch2 低 2 位在 p2[6..7]，中 8 位在 p3，高 1 位在 p4[0]
        ch3 = ((p4>>1) | p5<<7) & 0x7FF       -> ch3 低 7 位在 p4[1..7]，高 4 位在 p5[0..3]
    """
    ch0 &= 0x7FF
    ch1 &= 0x7FF
    ch2 &= 0x7FF
    ch3 &= 0x7FF

    p = [0] * 6
    p[0] = ch0 & 0xFF
    p[1] = (ch0 >> 8) & 0x07            # ch0 高 3 位
    p[1] |= (ch1 & 0x1F) << 3           # ch1 低 5 位 -> p1[3..7]
    p[2] = (ch1 >> 5) & 0x3F            # ch1 高 6 位 -> p2[0..5]
    p[2] |= (ch2 & 0x03) << 6           # ch2 低 2 位 -> p2[6..7]
    p[3] = (ch2 >> 2) & 0xFF            # ch2 中间 8 位 -> p3
    p[4] = (ch2 >> 10) & 0x01           # ch2 最高 1 位 -> p4[0]
    p[4] |= (ch3 & 0x7F) << 1           # ch3 低 7 位 -> p4[1..7]
    p[5] = (ch3 >> 7) & 0x0F            # ch3 高 4 位 -> p5[0..3]
    return bytes(p)


def build_remote_frame(
    ch0: int = CH_MIDDLE,
    ch1: int = CH_MIDDLE,
    ch2: int = CH_MIDDLE,
    ch3: int = CH_MIDDLE,
    switch_toggle: int = 0,
    pause_button: int = 0,
    left_button: int = 0,
    right_button: int = 0,
    dial_wheel: int = 0,
    trigger_button: int = 0,
    mouse_x: int = 0,
    mouse_y: int = 0,
    mouse_z: int = 0,
    mouse_press_l: int = 0,
    mouse_press_r: int = 0,
    mouse_press_mid: int = 0,
    key: int = 0,
) -> bytes:
    """组一帧完整的 VT13 遥控帧（21 字节，含帧头与 CRC16）。

    各按钮/拨轮取值与固件解码语义一致：
      - switch_toggle：CNS 三档开关 2bit（payload[5] bit4~5）
      - pause_button：中间按钮 1bit（payload[5] bit6）
      - left_button：左上按钮 1bit（payload[5] bit7）
      - right_button：右上按钮 1bit（payload[6] bit0）
      - dial_wheel：左上拨轮 11bit（payload[6] bit1~7 + payload[7] bit0~3）
      - trigger_button：右上扳机 1bit（payload[7] bit4）
    """
    # 17 字节载荷，先全 0，再按位填
    p = [0] * 17

    # 前 6 字节：摇杆（ch0~ch3 各 11bit 位压缩）
    p[0:6] = _pack_ch(ch0, ch1, ch2, ch3)

    # payload[5] 的 bit4~7 是 switch_toggle/pause/left（低 4 位已被 ch3 高位占用）
    p[5] |= (switch_toggle & 0x03) << 4
    p[5] |= (pause_button & 0x01) << 6
    p[5] |= (left_button & 0x01) << 7

    # payload[6] bit0 = right_button；bit1~7 = 拨轮低 7 位
    p[6] = (right_button & 0x01) | ((dial_wheel & 0x7F) << 1)
    # payload[7] bit0~3 = 拨轮高 4 位；bit4 = 扳机
    p[7] = ((dial_wheel >> 7) & 0x0F) | ((trigger_button & 0x01) << 4)

    # 鼠标 x/y/z 各 int16 小端
    for idx, val in ((8, mouse_x), (10, mouse_y), (12, mouse_z)):
        v = val & 0xFFFF
        p[idx] = v & 0xFF
        p[idx + 1] = (v >> 8) & 0xFF

    # payload[14]：bit0 左键、bit2 右键、bit4 中键
    p[14] = (mouse_press_l & 0x01) | ((mouse_press_r & 0x01) << 2) | ((mouse_press_mid & 0x01) << 4)

    # payload[15..16]：键盘 16 位位图，小端
    p[15] = key & 0xFF
    p[16] = (key >> 8) & 0xFF

    body = bytes([HEAD0, HEAD1]) + bytes(p)
    return append_crc16(body)
