"""通用信号记录的离线回归测试。"""
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

from hil.debug_platform import signals


class SignalBufferTests(unittest.TestCase):
    def setUp(self):
        clock = patch.object(signals, "time", return_value=100.0)
        self.clock = clock.start()
        self.addCleanup(clock.stop)
        self.buffer = signals.SignalBuffer(window_seconds=4, max_samples=8)

    def test_incremental_read_keeps_simultaneous_and_late_samples(self):
        self.buffer.push("voltage", 10, t=99)
        first = self.buffer.capture()
        self.assertTrue(first["reset"])
        self.buffer.push("voltage", 11, t=99)
        self.buffer.push("voltage", 9, t=98)
        self.buffer.push("voltage", 12, t=99)
        self.buffer.push("current", 1, t=98)
        delta = self.buffer.capture(after=first["cursor"])
        self.assertFalse(delta["reset"])
        self.assertEqual(delta["series"], {
            "voltage": [(98000, 9), (99000, 11), (99000, 12)],
            "current": [(98000, 1)],
        })
        self.assertEqual(delta["cursor"], 5)
        empty = self.buffer.capture(after=delta["cursor"])
        self.assertFalse(empty["reset"])
        self.assertEqual(empty["series"], {})
        self.assertEqual(empty["cursor"], delta["cursor"])

    def test_idle_sources_age_out_together_across_all_reader_apis(self):
        self.buffer.push("voltage", 11)
        self.buffer.push("temperature", 24, t=97)
        self.clock.return_value = 101
        self.assertEqual(self.buffer.snapshot(), {
            "voltage": [(-1000.0, 11)], "temperature": [(-4000.0, 24)]
        })
        self.clock.return_value = 101.5
        self.assertEqual(self.buffer.capture()["series"], {"voltage": [(100000, 11)]})
        self.assertEqual(self.buffer.names(), ["voltage"])
        self.assertIsNone(self.buffer.latest("temperature"))
        self.assertEqual(self.buffer.series("temperature"), [])
        self.assertEqual(self.buffer.series("voltage"), [(100, 11)])
        self.clock.return_value = 105
        self.assertEqual(self.buffer.names(), [])

    def test_global_capacity_bounds_dynamic_channels_and_resets_lost_cursors(self):
        for index in range(20):
            self.buffer.push(f"ch{index}", index)
        snap = self.buffer.capture(after=1)
        self.assertTrue(snap["reset"])
        self.assertEqual(snap["cursor"], 20)
        self.assertEqual(set(snap["series"]), {f"ch{i}" for i in range(12, 20)})
        self.assertFalse(self.buffer.capture(after=12)["reset"])
        self.assertEqual(self.buffer.capture(after=21), snap)

    def test_read_time_window_stays_current_when_sources_stop(self):
        self.buffer.push("voltage", 11)
        first = self.buffer.capture()
        self.clock.return_value = 102
        delta = self.buffer.capture(after=first["cursor"])
        self.assertEqual(delta["now_ms"], 102000)
        self.assertEqual(delta["window_ms"], 4000)
        self.assertEqual(delta["series"], {})
        self.clock.return_value = 105
        self.buffer.push("old", 1, t=100)
        self.assertEqual(self.buffer.capture()["series"], {})

    def test_multiple_writers_share_one_cursor(self):
        buffer = signals.SignalBuffer(window_seconds=10, max_samples=500)
        def write_channel(index):
            for value in range(100):
                buffer.push(f"ch{index}", value)
        with ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(write_channel, range(4)))
        snap = buffer.capture(after=0)
        self.assertFalse(snap["reset"])
        self.assertEqual(snap["cursor"], 400)
        for index in range(4):
            self.assertEqual([v for _, v in snap["series"][f"ch{index}"]], list(range(100)))


if __name__ == "__main__":
    unittest.main()
