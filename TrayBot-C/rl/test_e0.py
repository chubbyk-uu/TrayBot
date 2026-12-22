"""V4 教师零阶保持的时序、限幅和回放。"""
import json
import unittest
from collections import Counter

import numpy as np

from e0 import ROOT, STAND, diagnostics, load_plan, rollout


class TeacherHold(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = load_plan()

    def test_manifest(self):
        seeds = {c["spec"]["seed"] for c in self.plan}
        self.assertEqual(seeds, set(range(920100, 920148)))
        self.assertEqual(Counter(c["id"].split("/")[0] for c in self.plan),
                         dict(flat=12, mixed=12, local=12, disturb=12))
        public = (ROOT/"reference/course-v1/plan.jsonl").read_text().splitlines()
        self.assertTrue(seeds.isdisjoint(json.loads(x)["spec"]["seed"] for x in public))

    def test_identity(self):
        plan = [self.plan[26], self.plan[-3]]
        ref, a, cols = rollout(plan, 2)
        raw, b, fields = rollout(plan, 1, 500)
        self.assertEqual(cols, fields)
        self.assertEqual(ref, raw)
        np.testing.assert_array_equal(a.view("u8"), b.view("u8"))
        stats, empty, _ = rollout(plan, 2, 500, record=False)
        self.assertEqual(stats, raw)
        self.assertEqual(empty.size, 0)

    def test_clocks_and_actuator(self):
        for hz, limited, offset, half in [(100, False, 0, False), (200, True, 0, True),
                                          (250, True, 1000, False), (500, True, 0, False)]:
            with self.subTest(hz=hz):
                case = self.plan[26]
                plan = [dict(case, spec=dict(case["spec"], half=half, lag_ms=3))]
                rows, a, cols = rollout(plan, 1, hz, limited, offset)
                def field(key):
                    return a[0, :, cols[key]]
                t = np.arange(16000)*1000
                pick = (t == 0) | (t % (1000000//hz) == offset)
                self.assertEqual(rows[0]["ticks"], len(t))
                self.assertEqual(rows[0]["decisions"], int(pick.sum()))
                np.testing.assert_array_equal(field("decision")[:, 0], pick)
                np.testing.assert_array_equal(field("source")[:, 0], t//2000*2000)
                np.testing.assert_array_equal(field("body")[:, 0], t//2000*2000)
                last = np.maximum.accumulate(np.where(pick, np.arange(len(t)), 0))
                want = field("limited" if limited else "teacher")[last]
                want[pick] = field("teacher")[pick]
                np.testing.assert_array_equal(field("request"), want)
                np.testing.assert_array_equal(field("previous")[1:], field("applied")[:-1])
                self.assertTrue(np.any(field("limited") != field("applied")))
                self.assertGreater(diagnostics(a[0], cols)["clipped_ticks"], 0)

    def test_spectrum_and_stand(self):
        rows, a, cols = rollout([STAND], 1, 200, True, stand=True)
        self.assertTrue(rows[0]["pass"])
        self.assertFalse(a[0, :, cols["reference"]].any())
        a[0, :, cols["joint_rate"]] = np.sin(2*np.pi*70*np.arange(16000)[:, None]/1000)
        diag = diagnostics(a[0], cols)
        self.assertEqual(diag["hf_peak_hz"], 70)
        self.assertAlmostEqual(diag["hf_three_s"], np.sqrt(.5), places=5)

    def test_bad_clock(self):
        for hz, offset in [(300, 0), (200, 500), (250, 4000), (0, 1000)]:
            with self.assertRaisesRegex(RuntimeError, "invalid E0"):
                rollout(self.plan[:1], 1, hz, phase=offset)


if __name__ == "__main__":
    unittest.main()
