"""Offline tests through the HTTP handler without opening a network socket."""
import io
import json
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from hil.debug_platform.datasource import DataSource
from hil.debug_platform.demo import DemoSource
from hil.debug_platform.server import Handler
from hil.debug_platform.signals import SignalBuffer


class MemoryHandler(Handler):
    def setup(self):
        self.rfile = self.request
        self.wfile = io.BytesIO()

    def finish(self):
        pass


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.buffer = SignalBuffer(window_seconds=60, max_samples=2)
        self.server = SimpleNamespace(buffer=self.buffer, source=None, session="test")

    def request(self, path):
        request = io.BytesIO(f"GET {path} HTTP/1.0\r\n\r\n".encode("ascii"))
        handler = MemoryHandler(request, ("test", 0), self.server)
        header, body = handler.wfile.getvalue().split(b"\r\n\r\n", 1)
        status = int(header.split(b" ", 2)[1])
        return status, header, body

    def test_static_entry_and_assets(self):
        status, _, body = self.request("/")
        self.assertEqual(status, 200)
        for path in ("/app.css", "/scope.js", "/app.js"):
            self.assertIn(path.encode(), body)
            self.assertEqual(self.request(path)[0], 200)

    def test_capture_retains_sequence_for_capacity_eviction(self):
        self.buffer.push("sample", 1)
        self.buffer.push("sample", 2)
        first = json.loads(self.request("/api/capture")[2])
        self.assertEqual(first["source"]["mode"], "idle")
        self.assertEqual(first["session"], "test")
        self.assertEqual(first["cursor"], 2)

        self.buffer.push("sample", 3)
        delta = json.loads(self.request("/api/capture?after=2")[2])
        self.assertFalse(delta["reset"])
        self.assertEqual(delta["floor"], 1)
        self.assertEqual(delta["series"]["sample"][0][1:], [3, 3])
        for invalid in ("", "-1", "no", "0&after=1"):
            self.assertEqual(self.request("/api/capture?after=" + invalid)[0], 400)

    def test_demo_exposes_synthetic_frames_and_signal_samples(self):
        buffer = SignalBuffer(window_seconds=60)
        source = DemoSource(buffer)
        source.start()
        self.addCleanup(source.stop)
        self.server.source = source
        self.server.buffer = buffer
        data = json.loads(self.request("/api/capture")[2])
        self.assertEqual(data["source"]["mode"], "demo")
        self.assertGreater(len(data["series"]["demo.voltage"]), 0)
        self.assertGreater(len(data["frames"]), 0)
        for frame in data["frames"]:
            self.assertLessEqual(frame["t_ms"], data["now_ms"])

    def test_input_start_error_is_visible_to_the_client(self):
        source = DataSource(self.buffer, uart_port="dummy")
        self.server.source = source
        with patch("hil.debug_platform.datasource.import_module",
                   side_effect=ModuleNotFoundError("driver unavailable")):
            source.start()
        self.addCleanup(source.stop)
        status = json.loads(self.request("/api/capture")[2])["source"]
        self.assertEqual(status["mode"], "live")
        self.assertEqual(status["inputs"],
                         [{"name": "UART", "device": "dummy", "error": "driver unavailable"}])

    def test_legacy_state_and_csv_routes(self):
        self.buffer.push("temperature", 24)
        state = json.loads(self.request("/api/state")[2])
        self.assertFalse(state["connected"])
        self.assertEqual(state["series"]["temperature"][0][1], 24)
        status, headers, body = self.request("/api/export")
        self.assertEqual(status, 200)
        self.assertIn(b"text/csv", headers)
        self.assertIn(b"signal,t_ms,value\r\n", body)
        self.assertIn(b"temperature", body)
