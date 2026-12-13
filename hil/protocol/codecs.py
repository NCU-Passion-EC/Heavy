"""通用字段编解码：按配置描述从字节流提取/写回字段。

分两类：
  1. 简单字段（byte + length + shift + mask + 字节序）→ 通用 get/set
  2. 位压缩字段（codec 指定）→ 走注册的自定义编解码器

codec 接口约定：
  - decode(data, spec) -> value     从整帧 data 里读出该字段
  - encode(data, spec, value)       把 value 写进 data（原地）

注意：vt13_ch 是「复合字段」，一次编码 ch0~ch3 四个通道，value 是 4 元组；
      单独编码一个通道没有意义，所以它在配置里作为一个字段出现。
"""


# ---- 简单字段：按 byte/length/shift/mask/字节序 提取 ----

def get_field(data: bytes, spec: dict):
    if "codec" in spec:
        return CODECS[spec["codec"]].decode(data, spec)

    byte = spec.get("byte", 0)
    length = spec.get("length", 1)
    shift = spec.get("shift", 0)
    mask = spec.get("mask")
    little_endian = spec.get("little_endian", False)
    big_endian = spec.get("big_endian", False)
    signed = spec.get("signed", False)
    ascii_mode = spec.get("ascii", False)

    if ascii_mode:
        return data[byte:byte + length].decode("ascii", errors="replace")

    if length == 1:
        val = data[byte]
        if shift:
            val >>= shift
        if mask is not None:
            val &= _parse_int(mask)
        return val

    raw = data[byte:byte + length]
    order = "little" if little_endian else "big"
    return int.from_bytes(raw, order, signed=signed)


def set_field(data: bytearray, spec: dict, value) -> None:
    if "codec" in spec:
        CODECS[spec["codec"]].encode(data, spec, value)
        return

    byte = spec.get("byte", 0)
    length = spec.get("length", 1)
    shift = spec.get("shift", 0)
    mask = spec.get("mask")
    little_endian = spec.get("little_endian", False)

    if length == 1:
        m = _parse_int(mask) if mask is not None else 0xFF
        cur = data[byte]
        cur &= ~(m << shift)
        cur |= (int(value) & m) << shift
        data[byte] = cur & 0xFF
        return

    raw = int(value).to_bytes(length, "little" if little_endian else "big",
                              signed=False)
    data[byte:byte + length] = raw


def _parse_int(s):
    if isinstance(s, int):
        return s
    return int(s, 0)


# ---- 自定义 codec ----

class _VT13ChCodec:
    """ch0~ch3 各 11bit，交织压缩在 payload[0..5]，与 remote_data.c 互逆。

    value 是 4 元组 (ch0, ch1, ch2, ch3)。
    """

    @staticmethod
    def decode(data, spec):
        p = data[0:6]
        ch0 = (p[0] | p[1] << 8) & 0x7FF
        ch1 = ((p[1] >> 3) | p[2] << 5) & 0x7FF
        ch2 = ((p[2] >> 6) | p[3] << 2 | p[4] << 10) & 0x7FF
        ch3 = ((p[4] >> 1) | p[5] << 7) & 0x7FF
        return (ch0, ch1, ch2, ch3)

    @staticmethod
    def encode(data, spec, value):
        ch0, ch1, ch2, ch3 = value
        ch0 &= 0x7FF
        ch1 &= 0x7FF
        ch2 &= 0x7FF
        ch3 &= 0x7FF
        data[0] = ch0 & 0xFF
        data[1] = ((ch0 >> 8) & 0x07) | ((ch1 & 0x1F) << 3)
        data[2] = ((ch1 >> 5) & 0x3F) | ((ch2 & 0x03) << 6)
        data[3] = (ch2 >> 2) & 0xFF
        data[4] = ((ch2 >> 10) & 0x01) | ((ch3 & 0x7F) << 1)
        data[5] = (ch3 >> 7) & 0x0F


class _VT13DialCodec:
    """拨轮 11bit：payload[6] bit1~7 + payload[7] bit0~3。"""

    @staticmethod
    def decode(data, spec):
        return ((data[6] >> 1) | (data[7] << 7)) & 0x7FF

    @staticmethod
    def encode(data, spec, value):
        v = int(value) & 0x7FF
        data[6] = (data[6] & 0x01) | ((v & 0x7F) << 1)
        data[7] = (data[7] & 0xF0) | ((v >> 7) & 0x0F)


CODECS = {
    "vt13_ch": _VT13ChCodec,
    "vt13_dial": _VT13DialCodec,
}
