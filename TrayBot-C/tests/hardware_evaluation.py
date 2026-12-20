"""核对底盘实验的尺寸、基线、配对方向和限幅。"""
from collections import Counter
import unittest

from drive_probe import report as probe_report
from generalization import fingerprint
from hardware_study import manifest, matched_depths, report
from roads import summarize
from torque_report import FIELDS, summary as torque_summary


class HardwareEvaluation(unittest.TestCase):
    def test_original_commands_and_depths(self):
        jobs = manifest()
        self.assertEqual(len(jobs), 2619)
        self.assertEqual(fingerprint(jobs),
                         '70b9129ee069fc9c0820e38c9d58a47195353f4fd0a70ff10d1eb87cd9c33a17')
        self.assertEqual(Counter(matched_depths(jobs).values()), dict.fromkeys([5, 10, 20, 30, 50, 80], 36))

    def test_drive_probe_counts_do_not_mix_recovery_and_grade(self):
        row = dict(mode="torque", first35=None, end="time", kind="step", passed=False, other_pass=False)
        result = probe_report([row, row | {"first35": 5.}, row | {"end": "rim"}])["torque"]
        self.assertEqual((result["never_crossed"], result["finished_under_35"], result["passed"]),
                         (2, 1, 0))

    def test_wheel_uprating_cannot_raise_gimbal_limit(self):
        data = dict(road=dict(covered=True), end="time", valid=True, log_drops=0, log_frames=1,
                    counts=dict(physics=1), ball_rms_mm=1, ball_peak_mm=5, speed_mae=0,
                    yaw_mae=0, stop_mae=0, peak_Nm=[5, 5, 4, 4])
        data["pass"] = True
        with self.assertRaises(ValueError):
            summarize(("", "", "", []), data)
        for values in ([5, 5, 4.001, 4], [5, 5, 4, 5], [7, 0, 0, 0], [4, 4, 4]):
            with self.assertRaises(ValueError):
                summarize(("", "", "", []), data | {"peak_Nm": values}, wheel_limit=6)

    def test_road_results_exclude_diagnostic_runs(self):
        for data in ({"tilt_study": {}}, {"trial": {"drive_probe": "speed"}}):
            with self.assertRaisesRegex(ValueError, "诊断"):
                summarize(("", "", "", []), data, wheel_limit=6)

    def test_gain_loss(self):
        rows = [dict(id=str(i), kind="step", suite="random", side="left", ground_geom="",
                     end="time") | {"pass": i == 0} for i in range(3)]
        base = {str(i): {"pass": str(i == 1)} for i in range(3)}
        stats = report(rows, base)["all"]
        self.assertEqual((stats["gained"], stats["lost"], stats["shared"]), (1, 1, 0))

    def test_torque_comparison_excludes_early_exits_from_means(self):
        data = {}
        for nm in (6, 7, 8):
            data[nm] = {}
            for k in ("shared", "lost", "new"):
                ok = k == "shared" or (k == "new" and nm > 6) or (k == "lost" and nm == 6)
                row = dict.fromkeys(FIELDS, str(nm if k == "shared" else 100))
                row.update(id=k, kind="route", suite="routes", maneuver="straight",
                           target_mps="1.2", replay_sha256=str(nm), end="time" if ok else "rim")
                row["pass"] = ok
                data[nm][k] = row
        result = torque_summary(data)
        self.assertEqual(result["6"]["shared"]["ball_peak_mm"], 6)
        self.assertEqual(result["8"]["routes_1.2"]["shared"], 1)
        self.assertEqual(result["7"]["routes_1.2"]["passed"], 2)
        self.assertEqual(result["pairs"]["6-8"]["losses"], ["lost"])
