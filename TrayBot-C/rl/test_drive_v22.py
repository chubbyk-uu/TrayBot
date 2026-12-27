import unittest
from collections import Counter
from unittest.mock import patch

import numpy as np

import drive_v22 as v22


class V22Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.replays = v22.jobs(("full",), ())

    def test_manifests(self):
        for name, count in (("quick", 114), ("full", 800), ("record", 10), ("switch", 72),
                            ("roll", 180), ("response", 2), ("stress", 262)):
            cases = [(s, r) for s, r in self.replays if v22.selected(s, [name])]
            self.assertEqual(len(cases), count*2)
            self.assertEqual(len({r["name"] for _, r in cases}), count*2)
        for s, _ in self.replays:
            self.assertEqual(v22.selected(s, ["stress"]),
                             v22.selected(s, ["switch", "roll", "record"]))

    def test_quick_archive(self):
        for dt, live, safe in (("1.0", 105, 104), ("0.5", 106, 105)):
            rows = [r for s, r in self.replays if r["dt"] == dt and v22.quick(s)]
            self.assertEqual(Counter(r["sport"] for r in rows), {"0": 57, "1": 57})
            self.assertEqual(sum(r["end"] == "time" for r in rows), live)
            self.assertEqual(sum(r["end"] == "time" and float(r["peak_mm"]) <= 100 for r in rows), safe)

    def test_physics_and_cost_separation(self):
        # Duplicate arm 0 at the trace boundary to test pairing independently
        # of the native trial masks. Replay an early end including its final tick.
        for dt in ("1.0", "0.5"):
            job = next((s,r) for s,r in self.replays if r["dt"] == dt and r["end"] == "rim"
                       and s["group"] == "roll")
            original = v22.trace(job[0], dt == "0.5", False, audit=True, v22=0)
            with patch.object(v22, "trace", return_value=original) as tr:
                tables = v22.evaluate(job, [0, 3])
                self.assertEqual([c.kwargs["v22"] for c in tr.call_args_list], [0, 3])
                corrupt = dict(job[1], peak_mm="0")
                with self.assertRaisesRegex(ValueError, "peak_mm"):
                    v22.evaluate((job[0], corrupt), [0])
            row, trial = tables["scores"]
            self.assertEqual(row["end"], "rim")
            self.assertEqual(row["qp_ticks"], row["solved"]+row["fallback_ticks"])
            self.assertNotIn("p99_us", row)
            self.assertGreater(tables["cost"][0]["p99_us"], 0)
            p, = tables["pairs"]
            self.assertEqual(p["gap_max_m"], 0.)
            self.assertEqual(p["common_s"], row["seconds"])
            self.assertEqual(p["delta_peak_mm"], 0.)
            self.assertEqual((p["both_live"], p["live"]), (0, 0))
            # Survivor-only statistics stay empty rather than hiding early ends.
            stats = list(v22.summary(tables["scores"], tables["pairs"]))
            self.assertTrue(all("finish_delta_ball_mm" not in r for r in stats))

    def test_common_clock(self):
        a = {k:np.zeros(1200) for k in v22.COMMON}
        b = {k:np.zeros(500) for k in v22.COMMON}
        a["bx"][500:] = .2
        b["by"][499] = .035
        a["y"][300:500] = 14.
        p = v22.common(a, b, 1000, arena=True)
        self.assertEqual((p["base_peak_mm"], p["trial_peak_mm"]), (0., 35.))
        self.assertEqual(p["base_lanes"], "center/cross")
        self.assertEqual(p["first_gap_25cm_s"], .301)
        b["raw_w"][3] = 1.
        with self.assertRaisesRegex(ValueError, "driver mismatch"):
            v22.common(a,b,1000)

    def test_reversal_stops_at_release(self):
        d = {k: np.zeros(500) for k in "raw_v raw_w v yaw ref_w shape_w demand_w limited bx by".split()}
        d["raw_w"][:100] = .4
        d["raw_w"][100:150] = -.4
        d["yaw"][:140] = .2
        d["yaw"][140:] = -.5
        d["by"][150:] = .15
        event, = v22.reversals(d, False)
        self.assertEqual((event["at_ms"], event["window_ms"], event["yaw_ms"]), (200, 100, ""))
        self.assertEqual(event["peak_mm"], 0.)
        self.assertAlmostEqual(event["wrong_deg"], np.degrees(.2*.080))
        self.assertAlmostEqual(event["overshoot_radps"], .1)


if __name__ == "__main__":
    unittest.main()
