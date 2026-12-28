"""V2.2 只在明确指定试验时改变原生控制。"""
import unittest

import numpy as np

from drive_suite import development, trace


class V22Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.case = next(s for s in development()
                        if s["id"] == "roll/bank_flip/1--1-15-0.38-straight-+1")

    def test_delivered_and_applied(self):
        for half in (False, True):
            _, d, a = trace(self.case, half, False, audit=True)
            from v22_timing import windows
            timing = dict(windows(a))
            self.assertEqual(len(timing["outer"]), len(a["t_us"][::5]))
            self.assertEqual(len(timing["inner"])+len(timing["outer"]), len(a["t_us"]))
            self.assertGreater(len(timing["solver"]), 0)
            outer = 20 if half else 10
            j = np.arange(0, len(a["t_us"]), 5)
            ok = a["qp_status"][j] == 2
            np.testing.assert_array_equal(a["t_us"][j[ok]]-a["qp_sample"][j[ok]], 10000)
            np.testing.assert_allclose(np.diff(d["demand_w"][::outer], prepend=0)/.01,
                                       a["yaw_accel"][j], atol=1e-10)
            raw = a["qp_delta_r"][j]
            prev = np.r_[0, a["corr_r"][j[:-1]]]
            # During active steering/drive no rest attenuation can be present.
            selected = ok & (a["qp_blend"][j] == 1) & (abs(d["raw_v"][::outer]) > 0)
            self.assertTrue(np.any(abs(raw[selected]) > .16))
            expect = prev + np.clip(np.clip(raw, -.16, .16)-prev, -.02, .02)
            np.testing.assert_allclose(a["corr_r"][j[selected]], expect[selected], atol=1e-10)
            target = a["shape_w"][j]+np.clip(a["qp_delta_w"][j], -.08, .08)
            np.testing.assert_allclose(a["target_w"][j[selected]], target[selected], atol=1e-10)

    def test_legacy_and_current_servo_targets(self):
        shoulder = next(s for s in development() if s["id"] == "slope/standard-2--1-shoulder")
        for mask, limit in ((448, 20), (448 | 512 | 1024, 25)):
            _, d = trace(shoulder, False, False, v22=mask)
            self.assertAlmostEqual(np.degrees(abs(d["goal_r"]).max()), limit, places=6)
            self.assertLessEqual(np.degrees(abs(d["goal_p"]).max()), limit + 1e-6)
            self.assertLess(np.degrees(abs(d["gr"]).max()), 30)

    def test_unknown_mask(self):
        with self.assertRaises((ValueError, RuntimeError)):
            trace(self.case, False, False, v22=32768)
        with self.assertRaises((ValueError, RuntimeError)):
            trace(self.case, False, False, v22=8192 | 16384)
