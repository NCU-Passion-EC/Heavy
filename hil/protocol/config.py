"""协议配置加载器：读 hil_config.json，提供统一查询接口。

配置驱动通用化的核心：协议细节（帧头、CRC、字段布局、CAN ID）全部进 JSON，
框架不硬编码任何具体协议。换工程 = 换一份配置 + 必要时补一个自定义 codec。

字段描述约定（在配置的 fields 里）：
  - 简单字段：{byte, length, shift, mask, signed, big/little_endian, ascii}
  - 位压缩字段：{codec: "vt13_ch"} 走自定义编解码器（见 codecs.py）
"""
import json
import os


class Config:
    def __init__(self, path: str):
        with open(path, "r", encoding="utf-8") as f:
            self._data = json.load(f)
        self.path = path
        self.name = self._data.get("name", "unknown")

    def __getitem__(self, key):
        return self._data[key]

    def get(self, key, default=None):
        return self._data.get(key, default)

    # ---- 便捷访问 ----
    @property
    def remote_frame(self):
        return self._data.get("remote_frame", {})

    @property
    def can_frames(self):
        return self._data.get("can_frames", {})

    @property
    def modes(self):
        return self._data.get("modes", {})

    @property
    def channels(self):
        return self._data.get("channels", {})

    def frame_info(self, frame_id):
        """按 CAN ID（整数或 '0x110' 字符串）查帧描述。"""
        key = frame_id if isinstance(frame_id, str) else f"0x{frame_id:X}"
        # 兼容十进制字符串和 0x 前缀
        candidates = [key, key.upper(), key.lower()]
        for c in candidates:
            if c in self._data.get("can_frames", {}):
                return self._data["can_frames"][c]
        # 尝试把整数转成 '0x110' 形式
        if isinstance(frame_id, int):
            alt = f"0x{frame_id:X}".lower()
            if alt in self._data.get("can_frames", {}):
                return self._data["can_frames"][alt]
        return None

    def can_frame_id(self, name: str) -> int:
        """按帧的语义名（如 'remote_broadcast'）反查 CAN ID。

        can_frames 段的 key 是 '0x110' 形式，value 里有 name 字段。
        找不到时返回 None。这是「配置即真相」的关键入口：用例按语义名取 ID，
        不硬编码数字，改协议只需改 hil_config.json。
        """
        for key, info in self._data.get("can_frames", {}).items():
            if info.get("name") == name:
                return int(key, 16)
        return None

    def remote_baudrate(self) -> int:
        """遥控注入串口的波特率（配置 channels.remote_uart.baudrate）。"""
        return self._data.get("channels", {}).get("remote_uart", {}).get("baudrate", 921600)

    def can_bitrate(self) -> int:
        """板间 CAN 的波特率（配置 channels.board_can.bitrate）。"""
        return self._data.get("channels", {}).get("board_can", {}).get("bitrate", 1000000)

    def mode(self, name: str) -> int:
        """按模式语义名（如 'PAUSE_BUTTON_PRESS'）取整数值。"""
        return self._data.get("modes", {}).get(name)


def load_config(path: str = None) -> Config:
    """加载配置，默认用 hil/ 下的 hil_config.json。

    先在 hil/ 目录（上一级）找，找不到再试当前目录，方便从不同 cwd 调用。
    """
    if path is None:
        here = os.path.dirname(os.path.abspath(__file__))  # hil/protocol
        hil_dir = os.path.dirname(here)                    # hil/
        candidates = [
            os.path.join(hil_dir, "hil_config.json"),
            os.path.join(here, "hil_config.json"),
        ]
        for c in candidates:
            if os.path.exists(c):
                path = c
                break
        else:
            path = candidates[0]
    return Config(path)
