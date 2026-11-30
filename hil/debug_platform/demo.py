"""调试平台离线演示：无真板时，用模拟数据源喂波形，验证前端效果。

用法：
    python3 -m hil.debug_platform.demo --port 8000

启动后浏览器打开 http://127.0.0.1:8000，能看到：
  - 实时数值表（模拟 IMU 姿态 + CAN 信号）
  - 波形图（正弦波等）
  - CAN 帧列表（模拟 0x110/0x150 帧）

目的：不接真板也能先看前端 UI 效果，验证波形/数值/帧列表都正常。
"""
import math
import threading
import time

from .signals import SignalBuffer
from . import server


def _simulate(buf: SignalBuffer):
    """后台线程持续推模拟信号。"""
    t0 = time.time()
    while True:
        t = time.time() - t0
        # 模拟 IMU pitch/yaw 正弦摆动
        buf.push("imu.pitch", round(math.sin(t * 2) * 0.8, 4))
        buf.push("imu.yaw", round(math.cos(t * 1.5) * 1.2, 4))
        buf.push("imu.mode", 2 if int(t) % 4 < 2 else 0)
        # 模拟 CAN 帧信号
        buf.push("can.0x130.cooling", int(200 + 100 * math.sin(t)))
        buf.push("can.0x130.heat", int(1000 + 300 * math.sin(t * 0.7)))
        time.sleep(0.05)  # 20Hz


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="调试平台离线演示")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args(argv)

    # 用模拟数据填充全局 BUF
    threading.Thread(target=_simulate, args=(server.BUF,), daemon=True).start()

    from http.server import ThreadingHTTPServer
    srv = ThreadingHTTPServer((args.host, args.port), server.Handler)
    print(f"调试平台演示已启动：http://{args.host}:{args.port}")
    print("（模拟数据源，无需真板；接真板请用 server.py --uart/--can）")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        srv.shutdown()


if __name__ == "__main__":
    main()
