"""配置驱动的遥控帧组帧器。

读 hil_config.json 的 remote_frame 段，通用地组出遥控帧。
位压缩字段（channels/dial_wheel）走 codec，其余按 byte/length/shift/mask 写。

设计：先组 payload（不含帧头、不含 CRC），字段的 byte 都是 payload 内相对偏移，
最后拼帧头 + payload + CRC。codec 直接操作 payload 字节，无需感知帧头偏移。
"""
from .crc import crc16
from .codecs import set_field


class FrameBuilder:
    def __init__(self, config):
        self._rf = config.remote_frame

    def build_remote(self, **kwargs) -> bytes:
        header = self._rf.get("header", [])
        crc_cfg = self._rf.get("crc", {})
        fields = self._rf.get("fields", {})
        total_len = self._rf.get("length", 21)

        payload_len = total_len - len(header) - crc_cfg.get("length", 2)
        payload = bytearray(payload_len)

        # 写各字段（byte 均为 payload 内偏移）
        for name, spec in fields.items():
            if name not in kwargs:
                continue
            set_field(payload, spec, kwargs[name])

        # 拼帧头 + payload
        body = bytes(header) + bytes(payload)

        # 算 CRC：默认覆盖整个 body（帧头 + payload）
        covers = crc_cfg.get("covers", [0, len(body)])
        crc = crc16(body[covers[0]:covers[1]])
        crc_bytes = crc.to_bytes(crc_cfg.get("length", 2),
                                 "little" if crc_cfg.get("little_endian", True)
                                 else "big")
        return body + crc_bytes
