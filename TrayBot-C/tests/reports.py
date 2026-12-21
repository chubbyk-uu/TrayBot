"""以合成序列检查离线报告的时间窗口。整车验收另用真实积分记录。"""

import unittest

import numpy as np
from road_report import crossing_stats, present
from model_study import summarize
from pathlib import Path
from run_paths import ROOT, new_run_target
import tempfile


class Study(unittest.TestCase):
    def test_compare_only_shared_successes(self):
        def case(key, passed, rms):
            return dict(id=key, kind="uphill", grade_deg=23, maneuver="", suite="transfer",
                        **{"pass": passed}, ball_rms_mm=rms, ball_peak_mm=5., speed_mae=None, yaw_mae=None)
        before = {r["id"]: r for r in [case("a", True, 2.), case("b", True, 5.), case("c", False, 10.)]}
        after = [case("a", True, 1.), case("b", False, 11.), case("c", True, 4.)]
        result = summarize({"model": "gradient"}, after, before, "checksum")
        self.assertEqual(result["gained"], ["c"])
        self.assertEqual(result["lost"], ["b"])
        self.assertEqual(result["all"]["ball_rms_mm"], [2., 1.])
        self.assertEqual(result["steep"]["shared"], 1)
        self.assertNotIn("speed_mae", result["all"])
        self.assertEqual(result["evidence_sha256"], "checksum")

    def test_gpu_samples_ignore_na_and_other_card(self):
        try:
            from display_memory import memory_samples
        except ModuleNotFoundError as exc:
            if exc.name == "matplotlib":
                self.skipTest("未安装绘图依赖")
            raise
        with tempfile.TemporaryDirectory() as name:
            gpu = Path(name) / "g.csv"
            gpu.write_text("time,id,name,used,total\n" + "t,0,gpu,[N/A],0\nt,1,gpu,512,0\n" * 40)
            self.assertIsNone(memory_samples(gpu, 0))
            self.assertEqual(memory_samples(gpu, 1), (512, 512, 34))
            self.assertIsNone(memory_samples(gpu, None))


class Commands(unittest.TestCase):
    def test_historical_command(self):
        archived = {"cmd": "/old/bin road --headless --controller mpc --out run/test"}
        self.assertEqual(present(archived), "./build/traybot road --headless --controller mpc "
                         "--hardware base --legacy-sensors")

    def test_fresh_experiment_directory(self):
        (ROOT / "run").mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir=ROOT / "run") as folder:
            target = Path(folder)
            (target / "alias").symlink_to(ROOT / "results")
            self.assertFalse(new_run_target(target))
            self.assertFalse(new_run_target(ROOT / "run"))
            self.assertFalse(new_run_target(target / "alias" / "new"))
            self.assertTrue(new_run_target(target / "new"))


class CrossingStats(unittest.TestCase):
    def test_crossing_includes_entry_and_last_half_second_tick(self):
        for dt in (0.001, 0.0005):
            with self.subTest(dt=dt):
                steps = round(0.5 / dt) + 2
                radius = np.zeros(steps + 2)
                radius[0] = radius[-1] = 90
                radius[1], radius[-2] = 15, 20
                r = {
                    "dir": "crossing",
                    "entry_s": 2 * dt,
                    "clear_s": 3 * dt,
                    "local_ball_peak_mm": 20.0,
                    "local_ball_rms_mm": 25.0 / np.sqrt(steps),
                }
                crossing_stats(r, radius, dt)
                self.assertAlmostEqual(r["local_inside_5_fraction"], 1 - 2 / steps)
                self.assertAlmostEqual(r["local_inside_15_fraction"], 1 - 1 / steps)
                self.assertEqual(r["local_inside_30_fraction"], 1.0)

    def test_stopped_before_clearing(self):
        r = {
            "dir": "early",
            "entry_s": 0.002,
            "clear_s": None,
            "local_ball_peak_mm": 10.0,
            "local_ball_rms_mm": 10.0,
        }
        crossing_stats(r, np.array([50, 10, 10]), 0.001)
        self.assertEqual(r["local_inside_10_fraction"], 1.0)

    def test_missing_crossing_is_not_perfect_centering(self):
        r = {
            "dir": "none",
            "entry_s": None,
            "clear_s": None,
            "local_ball_rms_mm": None,
            "local_ball_peak_mm": None,
        }
        crossing_stats(r, np.array([0]), 0.001)
        self.assertNotIn("local_inside_5_fraction", r)

    def test_reject_inconsistent_timestamps_or_values(self):
        base = {
            "dir": "bad",
            "entry_s": 0.002,
            "clear_s": 0.003,
            "local_ball_peak_mm": 1.0,
            "local_ball_rms_mm": 1.0,
        }
        for change in (
            {"entry_s": 0},
            {"entry_s": 0.0015},
            {"clear_s": 0.004},
            {"clear_s": 0.001},
            {"local_ball_peak_mm": 0.9},
            {"local_ball_rms_mm": 1.1},
        ):
            with self.subTest(change=change), self.assertRaises(ValueError):
                crossing_stats({**base, **change}, np.ones(3), 0.001)


if __name__ == "__main__":
    unittest.main()
