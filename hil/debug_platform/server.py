"""调试平台 Web 服务器：实时数值 + Canvas 波形 + CAN 帧列表。

零第三方依赖（http.server + Canvas 手绘）。启动：

    python3 -m hil.debug_platform.server --uart /dev/ttyUSB0 --can can0
    # 或只开 CAN：python3 -m hil.debug_platform.server --can can0
    # 浏览器打开 http://127.0.0.1:8000

页面能力：
  - 实时数值表：各信号最新值（IMU 姿态、CAN 帧字段等）
  - 波形图：信号随时间变化（Canvas 手绘，自动缩放，可勾选要显示哪几条）
  - CAN 帧列表：最近抓到的帧 + 解析字段
"""
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

from .signals import SignalBuffer
from .datasource import DataSource

# 全局状态
BUF = SignalBuffer(window_seconds=10.0)
SRC = None


def _start(uart_port, can_channel, can_interface):
    global SRC
    if SRC is not None:
        return
    SRC = DataSource(BUF, uart_port=uart_port, can_channel=can_channel,
                     can_interface=can_interface)
    SRC.start()


def _stop():
    global SRC
    if SRC is not None:
        SRC.stop()
        SRC = None


HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>调试平台</title>
<style>
  :root { color-scheme: dark; }
  * { box-sizing: border-box; }
  body { margin:0; font-family:-apple-system,Segoe UI,Roboto,monospace; background:#0d1015; color:#d6dbe3; }
  header { padding:12px 20px; border-bottom:1px solid #1f2530; display:flex; align-items:baseline; gap:12px; }
  header h1 { margin:0; font-size:17px; color:#6fa8ff; }
  header span { font-size:12px; color:#7a8390; }
  main { display:grid; grid-template-columns: 320px 1fr; gap:14px; padding:14px 20px; }
  .card { background:#151a22; border:1px solid #1f2530; border-radius:8px; padding:12px; }
  .card h2 { margin:0 0 10px; font-size:13px; color:#46b8a4; }
  table { width:100%; border-collapse:collapse; font-size:12px; }
  th,td { text-align:left; padding:4px 6px; border-bottom:1px solid #1f2530; }
  th { color:#7a8390; font-weight:normal; }
  td.v { color:#d0a04a; font-family:monospace; }
  #wave { width:100%; height:360px; background:#0d1015; border:1px solid #1f2530; border-radius:4px; display:block; }
  .legend { display:flex; flex-wrap:wrap; gap:10px; margin-top:8px; font-size:12px; }
  .legend label { cursor:pointer; display:flex; align-items:center; gap:4px; }
  .legend input { margin:0; }
  .dot { width:8px; height:8px; border-radius:2px; display:inline-block; }
  pre { background:#0d1015; border:1px solid #1f2530; border-radius:4px; padding:8px; font-size:11px; max-height:300px; overflow:auto; }
  .frame { border-bottom:1px solid #1f2530; padding:3px 0; }
  .id { color:#d0a04a; font-weight:bold; }
  .parsed { color:#46b8a4; }
  .hex { color:#8a94a0; }
</style>
</head>
<body>
<header>
  <h1>调试平台</h1>
  <span id="conn"></span>
  <button onclick="togglePause()" id="pauseBtn">暂停</button>
  <a href="/api/export" download><button>导出 CSV</button></a>
</header>
<main>
  <div class="card">
    <h2>实时数值</h2>
    <table id="vals"><thead><tr><th>信号</th><th>值</th></tr></thead><tbody></tbody></table>
    <div class="legend" id="legend"></div>
  </div>
  <div class="card">
    <h2>波形</h2>
    <canvas id="wave"></canvas>
    <div class="legend" id="waveLegend"></div>
    <h2 style="margin-top:14px">CAN 帧</h2>
    <pre id="can"></pre>
  </div>
</main>
<script>
const COLORS = ['#6fa8ff','#46b8a4','#d0a04a','#a98bf0','#e06a7a','#7ac07a','#f0a04a','#5aa0c8'];
let series = {};       // name -> [{t,v}]
let visible = {};      // name -> bool（波形显示）
let canFrames = [];    // 最近 CAN 帧
let paused = false;    // 波形暂停

function togglePause() {
  paused = !paused;
  document.querySelector('#pauseBtn').textContent = paused ? '继续' : '暂停';
}

async function refresh() {
  const d = await (await fetch('/api/state')).json();
  if (!paused) { series = d.series; }
  canFrames = d.can_frames;
  // 数值表
  const tbody = document.querySelector('#vals tbody');
  tbody.innerHTML = Object.keys(series).map(n =>
    `<tr><td>${n}</td><td class="v">${fmt(series[n][series[n].length-1]?.[1])}</td></tr>`).join('');
  // 波形 legend（只在第一次生成）
  const names = Object.keys(series);
  const wl = document.querySelector('#waveLegend');
  if (wl.dataset.names !== names.join(',')) {
    wl.dataset.names = names.join(',');
    names.forEach((n,i)=>{ if(visible[n]===undefined) visible[n]=true; });
    wl.innerHTML = names.map((n,i)=>`<label><input type="checkbox" ${visible[n]?'checked':''} onchange="visible['${n}']=this.checked"><span class="dot" style="background:${COLORS[i%COLORS.length]}"></span>${n}</label>`).join('');
  }
  // CAN 帧
  canFrames = d.can_frames;
  document.querySelector('#can').innerHTML = canFrames.map(f =>
    `<div class="frame"><span class="id">0x${f.id.toString(16)}</span> <span class="hex">${f.hex}</span>` +
    (f.parsed && Object.keys(f.parsed).length ? ` <span class="parsed">${JSON.stringify(f.parsed)}</span>`:'') + `</div>`).join('') || '（无）';
  document.querySelector('#conn').textContent = d.connected ? '已连接 '+d.conn : '未连接';
  draw();
}
function fmt(v){ return v===undefined?'—':(typeof v==='number'? (Number.isInteger(v)?v:v.toFixed(4)) : v); }

function draw() {
  const cv = document.querySelector('#wave');
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  cv.width = w*dpr; cv.height = h*dpr;
  const ctx = cv.getContext('2d');
  ctx.scale(dpr,dpr);
  ctx.fillStyle = '#0d1015'; ctx.fillRect(0,0,w,h);
  // 网格
  ctx.strokeStyle = '#1a212b'; ctx.lineWidth=1;
  for(let i=1;i<5;i++){ ctx.beginPath(); ctx.moveTo(0,h*i/5); ctx.lineTo(w,h*i/5); ctx.stroke(); }
  for(let i=1;i<10;i++){ ctx.beginPath(); ctx.moveTo(w*i/10,0); ctx.lineTo(w*i/10,h); ctx.stroke(); }
  // 各信号
  const names = Object.keys(series).filter(n=>visible[n]);
  names.forEach((n,i)=>{
    const pts = series[n];
    if(pts.length<2) return;
    const color = COLORS[i%COLORS.length];
    // 求 min/max
    let mn=Infinity,mx=-Infinity;
    for(const p of pts){ if(p[1]<mn)mn=p[1]; if(p[1]>mx)mx=p[1]; }
    if(mn===mx){mn-=1;mx+=1;}
    const tMin=pts[0][0], tMax=pts[pts.length-1][0]||1;
    ctx.strokeStyle=color; ctx.lineWidth=1.5; ctx.beginPath();
    pts.forEach((p,idx)=>{
      const x = (p[0]-tMin)/(tMax-tMin)*w;
      const y = h - (p[1]-mn)/(mx-mn)*(h-20) - 10;
      idx===0?ctx.moveTo(x,y):ctx.lineTo(x,y);
    });
    ctx.stroke();
  });
}

setInterval(refresh, 200);
refresh();
</script>
</body>
</html>"""


class Handler(BaseHTTPRequestHandler):
    def _json(self, obj):
        body = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(200)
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
            snap = BUF.snapshot()
            self._json({
                "connected": SRC is not None,
                "conn": (f"uart={SRC._uart_port} can={SRC._can_channel}" if SRC else ""),
                "series": snap,
                "can_frames": _recent_can_frames(),
            })
        elif self.path == "/api/export":
            self._export_csv()
        else:
            self.send_error(404)

    def _export_csv(self):
        """导出当前信号缓冲为 CSV（时间戳 + 各信号列）。"""
        import csv
        import io
        import time as _time
        snap = BUF.snapshot()
        names = sorted(snap.keys())
        # 建一个「时间戳 -> {name: value}」的映射（各信号采样时刻不同，按时间对齐）
        # 简化：以各信号自身时间序列导出，第一列是相对毫秒
        buf = io.StringIO()
        w = csv.writer(buf)
        w.writerow(["signal", "t_ms", "value"])
        for name in names:
            for t, v in snap[name]:
                w.writerow([name, t, v])
        body = buf.getvalue().encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/csv; charset=utf-8")
        self.send_header("Content-Disposition",
                         f'attachment; filename="debug_{int(_time.time())}.csv"')
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, *args):
        pass


def _recent_can_frames():
    """从数据源拿最近 CAN 帧。"""
    if SRC is not None:
        return SRC.recent_can_frames()
    return []


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="调试平台 Web 服务器")
    ap.add_argument("--uart", help="串口设备")
    ap.add_argument("--can", help="CAN 通道")
    ap.add_argument("--iface", default="socketcan")
    ap.add_argument("--port", type=int, default=8000)
    ap.add_argument("--host", default="127.0.0.1")
    args = ap.parse_args(argv)

    if args.uart or args.can:
        _start(args.uart, args.can, args.iface)

    server = ThreadingHTTPServer((args.host, args.port), Handler)
    print(f"调试平台已启动：http://{args.host}:{args.port}")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        _stop()
        server.shutdown()


if __name__ == "__main__":
    main()
