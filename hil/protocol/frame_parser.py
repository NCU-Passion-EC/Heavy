"""配置驱动的 CAN 帧解析器。

读 hil_config.json 的 can_frames 段，通用地解析某 ID 帧的字段。

用法：
    from hil.protocol.frame_parser import FrameParser
    parser = FrameParser(config)
    d = parser.parse(0x110, frame_bytes)   # -> dict 字段名 -> 值
"""
from .codecs import get_field


class FrameParser:
    def __init__(self, config):
        self._cfg = config

    def parse(self, frame_id, data: bytes) -> dict:
        """按配置解析一帧 CAN 数据，返回字段 dict。"""
        info = self._cfg.frame_info(frame_id)
        if info is None:
            return {}
        fields = info.get("fields", {})
        result = {}
        for name, spec in fields.items():
            result[name] = get_field(data, spec)
        return result
