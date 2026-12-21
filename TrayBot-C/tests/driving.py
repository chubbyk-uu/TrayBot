"""驾驶报告的命令保持、过障方向和损坏记录检查。"""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
from drive_endurance import measure, settled, version_label
from drive_return import crossing
from road_repeat import digest
from road_report import FRAME_DOUBLES


class Driving(unittest.TestCase):
    def test_controller_labels(self):
        self.assertEqual([version_label(v) for v in ("v1", "v2", "v21")], ["V1", "V2", "V2.1"])

    def test_settled_restarts_for_both_directions(self):
        a = np.repeat([0.0, 1.2, -1.2, 0.0], 4)
        expected = np.tile([False, False, True, True], 4)
        np.testing.assert_array_equal(settled(a, 0.001, 0.002), expected)

    def test_wheel_footprints_in_both_directions(self):
        # 一轮先进，另一轮稍后离开。同一段轨迹反向读出时左右顺序互换。
        w = np.column_stack([np.arange(10) + 0.1, np.arange(10) - 0.2])
        self.assertEqual(crossing(w, 2, 6, False), slice(2, 8))
        self.assertEqual(crossing(w[::-1], 2, 6, True), slice(3, 9))

    def test_incomplete_legs_rejected(self):
        w = np.column_stack([np.arange(10), np.arange(10)])
        for samples, back in ((w[:6], False), (w[4:][::-1], True), (w, True), (w[::-1], False)):
            with self.subTest(back=back), self.assertRaises(ValueError):
                crossing(samples, 2, 6, back)

    def test_motion_matches_inputs_and_digest(self):
        with tempfile.TemporaryDirectory() as name:
            path = Path(name)
            f = path / "replay.bin"
            a = np.zeros((10000, FRAME_DOUBLES))
            a[:, 0] = np.arange(1, 10001) / 1000
            a[:, 43] = 0.003
            a[1000:5000, 56] = 1.2
            a[1000:5000, 54] = 1.2
            f.write_bytes(b"TBV1REP1" + a.tobytes())
            meta = {
                "valid": True,
                "pass": True,
                "end": "time",
                "duration_s": 10,
                "command_drops": 0,
                "log_drops": 0,
                "ball_peak_mm": 3,
                "ball_rms_mm": 3,
                "rtf": 1,
                "trial": {"controller": "classical"},
                "peak_Nm": [0] * 4,
                "replay_sha256": digest(f),
            }
            (path / "metrics.json").write_text(json.dumps(meta))
            cmds = ((1, "w"), (5, "W"))
            stats, _, _ = measure(path, seconds=10, commands=cmds)
            self.assertEqual(stats["speed_steady_mae"], 0)
            self.assertAlmostEqual(stats["speed_steady_s"], 3.0)
            self.assertEqual(stats["inside_5"], 1)
            with self.assertRaisesRegex(ValueError, "输入"):
                measure(path, seconds=10, commands=((1, "s"), (5, "S")))
            with f.open("r+b") as dest:
                dest.seek(16)
                dest.write(b"modified")
            with self.assertRaisesRegex(ValueError, "摘要"):
                measure(path, seconds=10, commands=cmds)


if __name__ == "__main__":
    unittest.main()
