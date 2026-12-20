"""合成提交序列检验 MPC 路测审计工具。"""

import tempfile
import unittest
from pathlib import Path

from road_mpc import causes, check_plan
from road_repeat import digest


class Submission(unittest.TestCase):
    def setUp(self):
        context = tempfile.TemporaryDirectory()
        self.addCleanup(context.cleanup)
        self.plan = Path(context.name) / "mpc.csv"
        self.trace = Path(context.name) / "telemetry.csv"
        self.plan.write_text(
            "t_us,source_us,status,blend,submitted\n"
            "0,0,no_measurement,0,0\n"
            "10000,0,waiting,0,1\n"
            "20000,10000,solved,0.25,1\n"
            "30000,20000,no_measurement,0,0\n"
            "40000,0,stale,0,1\n"
            "50000,40000,solved,0.25,1\n"
        )
        self.trace.write_text(
            "t_us,estimate_valid_x,estimate_valid_y,limited\n"
            "0,0,0,0\n10000,1,1,0\n20000,1,1,0\n30000,1,1,1\n40000,1,1,0\n50000,1,1,0\n"
        )
        self.meta = {
            "trial": {"controller": "mpc", "async_mpc": False},
            "counts": {"outer": 6},
            "mpc_sha256": digest(self.plan),
            "mpc": {"status": {"solved": 2, "waiting": 1, "no_measurement": 2, "stale": 1}, "fallback": 3},
        }

    def test_reentry(self):
        _, missing = check_plan(self.plan, self.meta)
        self.assertEqual(missing, [0, 30000])
        self.assertEqual(causes(self.trace, missing), {"startup": 1, "limited": 1})

    def test_delayed_or_wrong_source(self):
        original = self.plan.read_text()
        for bad in ("20000,0,solved,0.25,1", "20000,10000,solved,0.50,1", "20000,20000,solved,0.25,1"):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, "求解来源"):
                self.plan.write_text(original.replace("20000,10000,solved,0.25,1", bad))
                check_plan(self.plan, {**self.meta, "mpc_sha256": digest(self.plan)})

    def test_valid_observation_needs_guard(self):
        self.trace.write_text(self.trace.read_text().replace("30000,1,1,1", "30000,1,1,0"))
        with self.assertRaisesRegex(ValueError, "没有请求"):
            causes(self.trace, [0, 30000])

    def test_blind_and_guard_have_separate_counts(self):
        self.trace.write_text(
            self.trace.read_text()
            .replace("20000,1,1,0", "20000,0,1,0")
            .replace("30000,1,1,1", "30000,1,0,1")
        )
        self.assertEqual(causes(self.trace, [0, 20000, 30000]), {"startup": 1, "blind": 1, "both": 1})


if __name__ == "__main__":
    unittest.main()
