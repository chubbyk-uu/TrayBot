"""实验对照严格配对，避免用短暂存活降低共同通过局的均值。"""
import unittest

from feedback_report import compare


def record(cmd, passed, peak):
    return {"cmd": cmd, "pass": str(passed), "kind": "step", "model_sha256": "same",
            "replay_sha256": "trace", "entry_mps": "2", "end": "time" if passed else "rim",
            "ball_peak_mm": str(peak), "ball_rms_mm": "5", "inside_15_fraction": ".9",
            "speed_mae": ".05", "yaw_mae": ".02"}


class FeedbackEvaluation(unittest.TestCase):
    def test_pairs_and_common_successes(self):
        base = {k: record("road", k != "y", 30) for k in "xyz"}
        test = {k: record("road --weighted-feedback", k != "x", 28 if k == "z" else 40)
                for k in "zyx"}
        r = compare(base, test)
        self.assertEqual((r["common"], r["gained"], r["lost"]), (1, 1, 1))
        self.assertEqual(r["common_mean"]["ball_peak_mm"], [30, 28])
        self.assertEqual(r["max_entry_delta_mps"], 0)

    def test_mismatched_comparisons_rejected(self):
        base = {"x": record("road", True, 30)}
        for override in [{"cmd": "road --seed 10 --impact-feedback"}, {"cmd": "road"},
                         {"model_sha256": "changed"}, {"pass": ""}]:
            trial = {"x": record("road --impact-feedback", True, 27) | override}
            with self.assertRaises(ValueError):
                compare(base, trial)
        with self.assertRaises(ValueError):
            compare(base, {})
