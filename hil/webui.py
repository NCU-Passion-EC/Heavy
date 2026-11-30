"""HIL 本地 Web GUI：浏览器打开，点按钮触发测试、看 CAN 抓帧结果。

零第三方依赖（只用 Python 标准库 http.server + json），复用命令行引擎。

启动：
    cd hil
    python3 -m webui            # 默认 http://127.0.0.1:8000
    python3 -m webui --port 9000

页面能力：
  - 配置串口 / CAN 设备路径
  - 点按钮注入遥控帧（切模式）
  - 实时显示监听到的 CAN 帧（ID + 解析字段）
  - 一键跑「遥控→模式→CAN广播」闭环
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .transport import UartLink, CanLink
from .inject.remote_injector import RemoteInjector
from .monitor.can_sniffer import CanSniffer
from .protocol.config import load_config
from .protocol.frame_parser import FrameParser
from .protocol.constants import REMOTE_DATA_ID, PAUSE_BUTTON_PRESS

# ---- 全局会话状态（单例，一个板子连接） ----
STATE = {
    "config": None,
    "uart": None,
    "can": None,
    "injector": None,
    "sniffer": None,
    "parser": None,
    "uart_port": "",
    "can_channel": "",
    "can_interface": "socketcan",
    "recent_frames": [],   # 最近抓到的帧（id + 解析 + 时间）
    "log": [],
}


def _log(msg: str) -> None:
    STATE["log"].append({"t": time.strftime("%H:%M:%S"), "msg": msg})
    if len(STATE["log"]) > 200:
        STATE["log"] = STATE["log"][-200:]


def _ensure_config():
    if STATE["config"] is None:
        STATE["config"] = load_config()
        STATE["parser"] = FrameParser(STATE["config"])


def _connect():
    """按 STATE 里的串口/CAN 参数建立连接。"""
    if STATE["uart"] is not None or STATE["can"] is not None:
        return  # 已连接

    _ensure_config()
    uart_port = STATE["uart_port"]
    can_channel = STATE["can_channel"]
    can_iface = STATE["can_interface"]

    if uart_port:
        STATE["uart"] = UartLink(port=uart_port, baudrate=115200)
        STATE["injector"] = RemoteInjector(STATE["uart"])
        _log(f"串口已连接：{uart_port}")
    if can_channel:
        STATE["can"] = CanLink(channel=can_channel, interface=can_iface, bitrate=1000000)
        STATE["sniffer"] = CanSniffer(STATE["can"])
        STATE["sniffer"].start()
        _log(f"CAN 已连接：{can_iface}:{can_channel}")

    # 后台线程把抓到的帧转成可展示的结构
    if STATE["sniffer"] is not None:
        threading.Thread(target=_pump_frames, daemon=True).start()


def _pump_frames():
    """持续把 CAN 抓到的帧转成 JSON 友好的结构。"""
    seen = 0
    while True:
        if STATE["sniffer"] is None:
            time.sleep(0.5)
            continue
        all_frames = STATE["sniffer"]._all
        if len(all_frames) > seen:
            for f in all_frames[seen:]:
                parsed = {}
                if STATE["parser"] is not None:
                    try:
                        parsed = STATE["parser"].parse(f.arb_id, f.data)
                    except Exception:  # noqa: BLE001
                        parsed = {}
                STATE["recent_frames"].append({
                    "id": f"0x{f.arb_id:X}",
                    "data": f.data.hex(" "),
                    "parsed": parsed,
                    "t": time.strftime("%H:%M:%S"),
                })
            if len(STATE["recent_frames"]) > 100:
                STATE["recent_frames"] = STATE["recent_frames"][-100:]
            seen = len(all_frames)
        time.sleep(0.1)


def _disconnect():
    for k in ("sniffer", "can", "uart", "injector"):
        obj = STATE.get(k)
        if obj is not None:
            try:
                if hasattr(obj, "stop"):
                    obj.stop()
                obj.close()
            except Exception:  # noqa: BLE001
                pass
            STATE[k] = None
    _log("已断开所有连接")


# ---- HTTP 处理 ----

HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>HIL 测试台</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body { margin:0; font-family:-apple-system,Segoe UI,Roboto,monospace; background:#0d1015; color:#d6dbe3; }
  header { padding:16px 20px; border-bottom:1px solid #1f2530; }
  header h1 { margin:0; font-size:18px; color:#6fa8ff; }
  header p { margin:4px 0 0; font-size:12px; color:#7a8390; }
  main { display:flex; gap:16px; padding:16px 20px; flex-wrap:wrap; }
  .card { background:#151a22; border:1px solid #1f2530; border-radius:8px; padding:14px; flex:1; min-width:280px; }
  .card h2 { margin:0 0 10px; font-size:14px; color:#46b8a4; }
  label { display:block; font-size:12px; color:#9aa3af; margin:8px 0 2px; }
  input { width:100%; padding:6px 8px; background:#0d1015; border:1px solid #2a3340; border-radius:4px; color:#d6dbe3; font-family:inherit; }
  button { margin-top:12px; padding:8px 14px; background:#1f6feb; color:#fff; border:none; border-radius:4px; cursor:pointer; font-family:inherit; }
  button:hover { background:#2a7fff; }
  button.sec { background:#2a3340; }
  button.sec:hover { background:#3a4554; }
  .row { display:flex; gap:8px; }
  .row button { flex:1; }
  pre { background:#0d1015; border:1px solid #1f2530; border-radius:4px; padding:10px; font-size:12px; overflow:auto; max-height:320px; }
  .frame { border-bottom:1px solid #1f2530; padding:4px 0; font-size:12px; }
  .id { color:#d0a04a; font-weight:bold; }
  .hex { color:#8a94a0; }
  .parsed { color:#46b8a4; }
  #status { font-size:12px; color:#e0805a; min-height:16px; margin-top:8px; }
</style>
</head>
<body>
<header>
  <h1>HIL 测试台</h1>
  <p>真板 + 上位机 · 注入遥控帧 / 监听 CAN 广播</p>
</header>
<main>
  <div class="card">
    <h2>连接</h2>
    <label>串口设备（注入遥控帧，如 /dev/ttyUSB0）</label>
    <input id="uart" placeholder="/dev/ttyUSB0">
    <label>CAN 通道（监听广播，如 can0）</label>
    <input id="can" placeholder="can0">
    <label>CAN 接口类型</label>
    <input id="iface" value="socketcan">
    <button onclick="connect()">连接</button>
    <button class="sec" onclick="disconnect()">断开</button>
    <div id="status"></div>
  </div>

  <div class="card">
    <h2>注入遥控帧（切模式）</h2>
    <div class="row">
      <button onclick="inject(0)">停止(LEFT)</button>
      <button onclick="inject(1)">跟随(RIGHT)</button>
      <button onclick="inject(2)">取头(PAUSE)</button>
      <button onclick="inject(4)">跟随(TRIGGER)</button>
    </div>
    <div class="row">
      <button class="sec" onclick="hold(2)">持续注入取头 2s</button>
      <button class="sec" onclick="runCase()">跑闭环用例</button>
    </div>
  </div>

  <div class="card">
    <h2>CAN 抓帧</h2>
    <pre id="frames">（尚未抓到帧）</pre>
  </div>

  <div class="card">
    <h2>日志</h2>
    <pre id="log"></pre>
  </div>
</main>
<script>
async function post(path, body) {
  const r = await fetch(path, {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(body||{})});
  return r.json();
}
function connect() {
  post('/api/connect', {uart:q('#uart').value, can:q('#can').value, iface:q('#iface').value})
    .then(d => { q('#status').textContent = d.ok ? '已连接' : d.err; refresh(); });
}
function disconnect() { post('/api/disconnect').then(refresh); }
function inject(mode) { post('/api/inject', {mode}).then(refresh); }
function hold(mode) { post('/api/hold', {mode, seconds:2}).then(refresh); }
function runCase() { post('/api/run_case').then(refresh); }
function q(s) { return document.querySelector(s); }
async function refresh() {
  const d = await (await fetch('/api/state')).json();
  q('#status').textContent = d.connected ? ('已连接 ' + d.uart + ' / ' + d.can) : '未连接';
  const frames = d.frames.map(f =>
    `<div class="frame"><span class="id">${f.id}</span> <span class="hex">${f.data}</span>` +
    (Object.keys(f.parsed).length ? ` <span class="parsed">${JSON.stringify(f.parsed)}</span>` : '') + `</div>`).join('');
  q('#frames').innerHTML = frames || '（尚未抓到帧）';
  q('#log').textContent = d.log.map(l => `[${l.t}] ${l.msg}`).join('\n');
  q('#frames').scrollTop = q('#frames').scrollHeight;
}
setInterval(refresh, 1000);
refresh();
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _html(self):
        body = HTML.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            self._html()
        elif self.path == "/api/state":
            self._json({
                "connected": STATE["uart"] is not None or STATE["can"] is not None,
                "uart": STATE["uart_port"],
                "can": f'{STATE["can_interface"]}:{STATE["can_channel"]}',
                "frames": STATE["recent_frames"],
                "log": STATE["log"],
            })
        else:
            self.send_error(404)

    def do_POST(self):
        length = int(self.headers.get("Content-Length", 0))
        body = json.loads(self.rfile.read(length) or b"{}")

        if self.path == "/api/connect":
            STATE["uart_port"] = body.get("uart", "")
            STATE["can_channel"] = body.get("can", "")
            STATE["can_interface"] = body.get("iface", "socketcan")
            try:
                _connect()
                self._json({"ok": True})
            except Exception as e:  # noqa: BLE001
                self._json({"ok": False, "err": str(e)})
        elif self.path == "/api/disconnect":
            _disconnect()
            self._json({"ok": True})
        elif self.path == "/api/inject":
            _ensure_config()
            mode = int(body.get("mode", 0))
            if STATE["injector"] is None:
                self._json({"ok": False, "err": "未连接串口"})
            else:
                STATE["injector"].send_mode(mode)
                _log(f"注入遥控帧 mode={mode}")
                self._json({"ok": True})
        elif self.path == "/api/hold":
            _ensure_config()
            mode = int(body.get("mode", 0))
            seconds = float(body.get("seconds", 2))
            if STATE["injector"] is None:
                self._json({"ok": False, "err": "未连接串口"})
            else:
                # hold 会阻塞，放到后台线程
                threading.Thread(target=STATE["injector"].hold,
                                 args=(seconds,), daemon=True).start()
                _log(f"持续注入 mode={mode} {seconds}s")
                self._json({"ok": True})
        elif self.path == "/api/run_case":
            self._json({"ok": True, "note": "闭环用例见命令行 python3 -m hil.cases.remote_to_can"})
        else:
            self.send_error(404)

    def log_message(self, *args):
        pass  # 静默访问日志


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="HIL 本地 Web GUI")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args(argv)

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"HIL 测试台已启动：http://{args.host}:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        _disconnect()
        server.shutdown()


if __name__ == "__main__":
    main()
