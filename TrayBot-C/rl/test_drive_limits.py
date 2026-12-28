import unittest

import numpy as np

from drive_limits import unchanged, window


class DriveLimitTest(unittest.TestCase):
    def test_bound_is_conservative_for_projection(self):
        row = dict(angle_ms=0, joint_r_deg=17, roll_rate=1.6, joint_p_deg=1, pitch_rate=1)
        self.assertTrue(unchanged(row, 1984 | 2048))
        self.assertFalse(unchanged(row, 1984 | 8192))
        row["roll_rate"] = .5
        self.assertTrue(unchanged(row, 1984 | 8192))
        row["angle_ms"] = 10
        self.assertFalse(unchanged(row, 1984 | 16384))

    def test_planar_ball_speed_and_shared_window(self):
        for hz in (1000, 2000):
            t = np.arange(2*hz)/hz
            data = dict(bx=.3*t, by=.4*t, raw_v=t, v=t, raw_w=t, yaw=t)
            data["by"][hz:] = 100
            result = window(data, hz, hz)
            for key in ("speed_rms", "speed_max", "out_max"):
                self.assertAlmostEqual(result[key], .5)
            self.assertAlmostEqual(result["lateral_max"], .4)
            data.update(bx=np.zeros_like(t), by=2.-t)
            self.assertEqual(window(data, hz, hz)["out_max"], 0.)
