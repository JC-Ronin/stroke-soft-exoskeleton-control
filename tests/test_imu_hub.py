"""IMU 汇集服务与站立静止核对测试（模拟帧、临时目录，不需要真实 IMU）。

    python -m unittest discover -s tests
"""

import csv
import json
import struct
import sys
import tempfile
import threading
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from exo_control import imu_hub, standing  # noqa: E402
from exo_control.session_common import Clock, new_session, valid_sid  # noqa: E402

DEVICES = Path(__file__).resolve().parent.parent / "configs" / "imu" / "devices.json"


def make_frame(device_id="WT5500015245", angle=(10.0, -20.0, 170.0), battery=3.85, ms=0):
    values = [1000, 0, 16384, 0, 0, 0, 0, 0, 0,
              *(int(a / 180 * 32768) for a in angle), 2500, int(battery * 100), -50, 13053]
    values = [max(-32768, min(32767, v - 65536 if v > 32767 else v)) for v in values]
    body = device_id.encode() + struct.pack("<6BH16h", 26, 11, 29, 10, 0, 0, ms, *values)
    return body + b"\r\n"


class ProtocolTests(unittest.TestCase):
    def test_parse_scales(self):
        sample = imu_hub.parse(make_frame())
        self.assertEqual(sample["id"], "WT5500015245")
        self.assertAlmostEqual(sample["acc"][2], 8.0, places=3)
        self.assertAlmostEqual(sample["angle"][0], 10.0, places=2)
        self.assertAlmostEqual(sample["battery"], 3.85)
        self.assertEqual(sample["version"], 13053)
        self.assertEqual(imu_hub.battery_percent(3.85), 60)

    def test_frames_resync(self):
        buffer = bytearray(b"xxWT" + make_frame() + make_frame()[:20])
        frames = list(imu_hub.frames(buffer))
        self.assertEqual(len(frames), 1)
        buffer.extend(make_frame()[20:])
        self.assertEqual(len(list(imu_hub.frames(buffer))), 1)

    def test_binding_validation(self):
        names = ["a", "b"]
        with self.assertRaises(ValueError):
            imu_hub.validate_binding({"a": "WT5500015245", "b": "WT5500015245"}, names)
        with self.assertRaises(ValueError):
            imu_hub.validate_binding({"c": "WT5500015245"}, names)
        self.assertEqual(imu_hub.validate_binding({"a": "WT5500015245"}, names), {"a": "WT5500015245", "b": ""})


class HubTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.root = Path(self.tmp.name)
        self.hub = imu_hub.Hub(DEVICES, self.root / "binding.json", (self.root,))
        self.ids = list(self.hub.binding.values())

    def tearDown(self):
        self.tmp.cleanup()

    def feed(self, seconds=1.0, rate=100, angle=(1.0, 2.0, 179.5)):
        end = time.monotonic_ns()
        count = int(seconds * rate)
        for i in range(count):
            mono = end - int((count - i) / rate * 1e9)
            # yaw 在 179.5° 与 -179.5° 之间来回跳（跨越 ±180°），实际只变化 1°。
            yaw = angle[2] if i % 2 else -angle[2]
            for device_id in self.ids:
                self.hub.on_frame(make_frame(device_id, (angle[0], angle[1], yaw)), mono,
                                  ("192.168.8.2", 9250), "tcp")
        return end - int(seconds * 1e9), end

    def test_status_ready(self):
        self.feed(2.0)
        status = self.hub.status()
        self.assertEqual(status["ready_count"], 7)
        self.assertEqual(status["segments"][0]["battery_pct"], 60)
        self.assertFalse(status["binding_verified"])

    def test_binding_file_reload(self):
        binding = dict(self.hub.binding, pelvic="WT5500099999")
        (self.root / "binding.json").write_text(json.dumps({"binding": binding, "verified": True}))
        self.hub.reload_binding()
        self.assertEqual(self.hub.binding["pelvic"], "WT5500099999")
        self.assertTrue(self.hub.binding_verified)

    def test_recording_long_csv(self):
        session = self.root / "patient" / "sid"
        session.mkdir(parents=True)
        clock = Clock(0).metadata()
        self.hub.start_recording(session, "sid_part001", clock)
        with self.assertRaises(ValueError):
            self.hub.start_recording(session, "sid_part002", clock)
        self.feed(0.5)
        summary = self.hub.stop_recording()
        self.assertEqual(summary["rows"], 7 * 50)
        with (session / "sid_part001_imu.csv").open(encoding="utf-8-sig") as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows), 350)
        self.assertEqual({r["segment"] for r in rows}, set(self.hub.binding))
        meta = json.loads((session / "sid_part001_imu_meta.json").read_text(encoding="utf-8"))
        self.assertEqual(meta["rows"], 350)

    def test_recording_outside_root_rejected(self):
        with tempfile.TemporaryDirectory() as other:
            with self.assertRaises(ValueError):
                self.hub.start_recording(other, "x", Clock(0).metadata())

    def test_standing_analyze(self):
        start, end = self.feed(5.0)
        segments = self.hub.window(start, end + 1)
        result = standing.analyze(segments, 5.0, 5.0)
        self.assertTrue(result["passed"], result["failures"])
        pelvic = result["segments"]["pelvic"]
        self.assertLess(pelvic["range_deg"]["yaw"], 1.5)
        self.assertGreater(abs(pelvic["mean_deg"]["yaw"]), 179)
        # 只按 pitch 判定：yaw 变化 1° 也不影响 0.5° 阈值下通过。
        self.assertTrue(standing.analyze(segments, 5.0, 0.5)["passed"])
        self.assertFalse(standing.analyze({"pelvic": {"samples": []}}, 5.0, 5.0)["passed"])

    def test_standing_judges_pitch_only(self):
        def segment(roll, pitch, yaw):
            # 100 Hz × 5 秒；三个轴分别在 0 与给定幅度之间来回变化。
            return {"device_id": "x", "samples": [[i, roll * (i % 2), pitch * (i % 2), yaw * (i % 2), 0, 0, 1, 0, 0, 0]
                                                  for i in range(500)]}
        calm = standing.analyze({"pelvic": segment(30.0, 1.0, 40.0)}, 5.0, 5.0)
        self.assertTrue(calm["passed"], calm["failures"])
        self.assertEqual(calm["segments"]["pelvic"]["pitch_range_deg"], 1.0)
        moved = standing.analyze({"pelvic": segment(0.0, 8.0, 0.0)}, 5.0, 5.0)
        self.assertFalse(moved["passed"])
        self.assertIn("pitch 变化 8.0°", moved["failures"][0])

    def test_standing_capture_saves_files(self):
        hub = self.hub

        class Client:
            def status(self, max_age=0):
                return hub.status()

            def window(self, start, end):
                return hub.window(start, end)

        class Bridge:
            session = {"session_id": "sid"}
            directory = self.root
            clock = Clock(0)
            updates = {}

            def ensure(self):
                pass

            def update(self, **fields):
                self.updates.update(fields)

        stop = threading.Event()
        feeder = threading.Thread(target=self._feed_live, args=(stop,), daemon=True)
        self.feed(2.0)
        feeder.start()
        try:
            bridge = Bridge()
            result = standing.capture(Client(), bridge, 1.0, 5.0, threading.Event(), nominal_rate_hz=40)
        finally:
            stop.set()
            feeder.join()
        self.assertTrue(result["passed"], result["failures"])
        self.assertTrue((self.root / "standing_calibration" / "try01.json").is_file())
        self.assertTrue((self.root / "sid_standing_calibration.json").is_file())
        self.assertTrue((self.root / "sid_standing_calibration_raw.csv").is_file())
        self.assertTrue(bridge.updates["standing_passed"])

    def _feed_live(self, stop):
        while not stop.is_set():
            mono = time.monotonic_ns()
            for device_id in self.ids:
                self.hub.on_frame(make_frame(device_id), mono, ("192.168.8.2", 9250), "tcp")
            time.sleep(0.01)


class SessionModeTests(unittest.TestCase):
    def test_mode_in_session_id(self):
        session = new_session("walk01", True, patient_id="P01", mode="ctrl-gait")
        self.assertIn("_ctrl-gait_walk01", session["session_id"])
        self.assertEqual(session["mode"], "ctrl-gait")
        valid_sid(session["session_id"])
        with self.assertRaises(ValueError):
            new_session("x", False, mode="bad")


if __name__ == "__main__":
    unittest.main()
