"""数据源解析：把串口字节流 / CAN 帧解析成「信号」。

云台 MiniPC 上行帧（uart6 → 视觉，125Hz，11 字节）：
    [0] 0xFF 帧头
    [1] mode（0 普通 / 2 自瞄）
    [2..3] pitch int16 大端，/1000 rad
    [4..5] yaw   int16 大端，/1000 rad
    [6] shoot_speed（当前固定 0）
    [7] aim_status
    [8..9] CRC16（MCRF4XX，覆盖 [0..7]，低字节在前）
    [10] 0xFE 帧尾

解析出信号：pitch、yaw、mode。
"""
from ..protocol.crc import crc16

MINIPC_TX_HEAD = 0xFF
MINIPC_TX_TAIL = 0xFE
MINIPC_TX_LEN = 11
MINIPC_TX_CRC_LEN = 9  # 覆盖 [0..8]


class MiniPcParser:
    """从字节流里切出 MiniPC 帧并解析。

    串口是字节流，可能粘包/半包，需要缓冲 + 滑动找帧头 + CRC 校验。
    """

    def __init__(self):
        self._buf = bytearray()

    def feed(self, chunk: bytes) -> list:
        """喂入一段字节，返回解析出的信号 dict 列表（可能 0 或多个）。"""
        self._buf.extend(chunk)
        results = []
        # 反复尝试从缓冲里找完整帧
        while True:
            frame = self._try_extract()
            if frame is None:
                break
            results.append(self._parse(frame))
        return results

    def _try_extract(self):
        """从缓冲头找一帧，找到则返回并消费，否则返回 None。"""
        buf = self._buf
        # 找帧头
        idx = buf.find(MINIPC_TX_HEAD)
        if idx < 0:
            # 没有帧头，只保留最后 1 字节（可能是半个帧头）
            if len(buf) > 1:
                del buf[:-1]
            return None
        if idx > 0:
            del buf[:idx]  # 丢弃帧头前的噪声
        if len(buf) < MINIPC_TX_LEN:
            return None  # 半包，等更多数据
        frame = bytes(buf[:MINIPC_TX_LEN])
        del buf[:MINIPC_TX_LEN]
        return frame

    @staticmethod
    def _parse(frame: bytes) -> dict:
        """校验并解析一帧，失败返回 None。"""
        if len(frame) != MINIPC_TX_LEN:
            return None
        if frame[0] != MINIPC_TX_HEAD or frame[-1] != MINIPC_TX_TAIL:
            return None
        # CRC16 覆盖 [0..8]
        crc_calc = crc16(frame[:MINIPC_TX_CRC_LEN - 1])
        crc_recv = frame[8] | (frame[9] << 8)
        if crc_calc != crc_recv:
            return None
        pitch = int.from_bytes(frame[2:4], "big", signed=True) / 1000.0
        yaw = int.from_bytes(frame[4:6], "big", signed=True) / 1000.0
        mode = frame[1]
        return {"pitch": round(pitch, 4), "yaw": round(yaw, 4), "mode": mode}
