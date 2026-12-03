"""Local web server for the read-only telemetry workspace."""
import argparse
import csv
import io
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit
from uuid import uuid4

from .datasource import DataSource
from .signals import SignalBuffer

STATIC = Path(__file__).with_name("static")
ASSETS = {
    "/": ("index.html", "text/html; charset=utf-8"),
    "/index.html": ("index.html", "text/html; charset=utf-8"),
    "/app.css": ("app.css", "text/css; charset=utf-8"),
    "/app.js": ("app.js", "text/javascript; charset=utf-8"),
    "/scope.js": ("scope.js", "text/javascript; charset=utf-8"),
}


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        request = urlsplit(self.path)
        if request.path in ASSETS:
            name, content_type = ASSETS[request.path]
            self._send((STATIC / name).read_bytes(), content_type)
        elif request.path == "/api/capture":
            self._capture(request.query)
        elif request.path == "/api/state":
            status, frames = self._source_state()
            self._json({
                "connected": status["mode"] == "demo" or any(
                    not item["error"] for item in status["inputs"]
                ),
                "conn": status["label"],
                "series": self.server.buffer.snapshot(),
                "can_frames": frames[-50:],
            })
        elif request.path == "/api/export":
            self._export_csv()
        else:
            self.send_error(404)

    def _source_state(self):
        source = self.server.source
        if source is None:
            return {"mode": "idle", "label": "", "inputs": []}, []
        return source.status(), source.recent_can_frames()

    def _capture(self, query):
        raw_cursor = parse_qs(query, keep_blank_values=True).get("after")
        try:
            after = None if raw_cursor is None else int(raw_cursor[0])
            if after is not None and (len(raw_cursor) != 1 or after < 0):
                raise ValueError
        except ValueError:
            self.send_error(400, "Invalid capture cursor")
            return

        status, frames = self._source_state()
        result = self.server.buffer.capture(after, with_sequence=True)
        cutoff = result["now_ms"] - result["window_ms"]
        result.update(session=self.server.session, source=status, frames=[
            frame for frame in frames if cutoff <= frame["t_ms"] <= result["now_ms"]
        ])
        self._json(result)

    def _export_csv(self):
        series = self.server.buffer.snapshot()
        output = io.StringIO()
        writer = csv.writer(output)
        writer.writerow(["signal", "t_ms", "value"])
        for name, points in sorted(series.items()):
            writer.writerows((name, t, value) for t, value in points)
        self._send(output.getvalue().encode("utf-8"), "text/csv; charset=utf-8",
                   attachment="debug.csv")

    def _json(self, value):
        self._send(json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8"),
                   "application/json; charset=utf-8")

    def _send(self, body, content_type, *, attachment=None):
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        if attachment:
            self.send_header("Content-Disposition", f'attachment; filename="{attachment}"')
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def log_message(self, *args):
        pass


class DebugServer(ThreadingHTTPServer):
    def __init__(self, address, buffer, source=None):
        super().__init__(address, Handler)
        self.buffer = buffer
        self.source = source
        self.session = uuid4().hex


def argument_parser(description):
    parser = argparse.ArgumentParser(description=description)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8000)
    return parser


def serve(args, buffer, source=None):
    with DebugServer((args.host, args.port), buffer, source) as server:
        try:
            if source is not None:
                source.start()
            host, port = server.server_address
            print(f"调试平台已启动：http://{host}:{port}", flush=True)
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            if source is not None:
                source.stop()


def main(argv=None):
    parser = argument_parser("调试平台 Web 服务器")
    parser.add_argument("--uart", help="串口设备")
    parser.add_argument("--can", help="CAN 通道")
    parser.add_argument("--iface", default="socketcan")
    args = parser.parse_args(argv)

    buffer = SignalBuffer(window_seconds=60)
    source = None
    if args.uart or args.can:
        source = DataSource(buffer, uart_port=args.uart, can_channel=args.can,
                            can_interface=args.iface)
    serve(args, buffer, source)


if __name__ == "__main__":
    main()
