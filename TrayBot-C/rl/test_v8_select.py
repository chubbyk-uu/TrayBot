"""只用合成数据校验窗口、早停和告警边界。"""

import unittest

import numpy as np
from v8_candidates import free_parking, pairs
from v8_rescreen import DIRECTIONS, alternating
from v8_select import Monitor, rank, score, shortlist, stop_stats


def sample(n, locks=20, mm=100.0, eligible=True, road=33):
    r = {"batch": n, "eligible": eligible, "road": road, "max_mm": 8.5}
    for d in DIRECTIONS:
        r[d + "_locked"] = locks
        r[d + "_p90_mm"] = mm
    return r


class Screening(unittest.TestCase):
    def test_worst_park_is_not_always_the_nominal_vehicle(self):
        park = [
            {
                "id": str(i),
                "half": "True",
                "group": "park",
                "pitch": "0.14",
                "net_mm": str(i),
                "end": "time",
            }
            for i in range(18)
        ]
        park.append(dict(park[-1], half="False", net_mm="200"))
        result = free_parking(park, "True")
        self.assertEqual(result["free_park_complete"], 18)
        self.assertEqual(result["free_max_mm"], "17")

    def test_equal_road_totals_can_hide_regressions(self):
        rows = [
            {
                "half": "False",
                "group": "road",
                "id": f"road/{i}",
                "seed": str(i),
                "passed": str(i != 0),
                "speed": "1.0" if i > 1 else "5.0",
                "yaw": "0",
                "stop": "0",
                "rms": "10",
                "peak": "15",
                "end": "time",
            }
            for i in range(48)
        ]
        other = [dict(r, passed=str(r["seed"] != "1")) for r in reversed(rows)]
        r = pairs({"free": rows}, {"free": other}, "False", "hybrid")
        self.assertEqual((r["gained"], r["lost"], r["shared"]), ("0", "1", 46))
        self.assertEqual(r["current_speed"], 1.0)

    def test_oscillation(self):
        flip = np.tile([1.0, -1.0], 10)
        self.assertTrue(alternating(np.r_[5.0, 0.0, flip + 4.0])["alarm25"])
        self.assertFalse(alternating(0.99 * flip)["alarm25"])
        self.assertFalse(alternating(2 * flip[:19])["alarm25"])
        self.assertFalse(alternating(np.ones(40) * 12)["alarm25"])
        self.assertFalse(alternating(4 * np.sin(np.pi * np.arange(50) / 2))["alarm25"])
        self.assertFalse(alternating(np.r_[np.zeros(19), 20])["alarm25"])

    def test_hold_and_survival_are_different(self):
        rows = [
            {
                "kind": d,
                "deck": str(i % 2),
                "height": str(i // 2),
                "mode": "density",
                "end": "time",
                "locked_final": "1",
                "distance_mm": "200",
                "on_slope": True,
                "amp25": "0.01",
                "alarm25": False,
                "final4_mps": ".001",
            }
            for d in DIRECTIONS
            for i in range(20)
        ]
        rows[0].update(end="tilt", alarm25=True, locked_final="", distance_mm="", on_slope=False)
        rows[1].update(locked_final="0")
        rows[2].update(on_slope=False)
        result = stop_stats(rows)
        self.assertEqual(
            [result["uphill_" + k] for k in ("complete", "locked", "remain", "alerts")], [19, 18, 18, 1]
        )
        self.assertEqual(result["uphill_median_mm"], 200)
        self.assertEqual(result["downhill_complete"], 20)

    def test_no_future_leakage_or_missing_neighbor(self):
        m = Monitor()
        self.assertIsNone(m.add(sample(5000))["best"])
        self.assertIsNone(m.add(sample(5050))["best"])
        self.assertEqual(m.add(sample(5100))["best"], 5050)
        with self.assertRaises(ValueError):
            m.add(sample(5200))
        m.add(sample(5150, eligible=False))
        m.add(sample(5200))
        m.add(sample(5250))
        self.assertEqual(len(m.windows), 1)

    def test_patience_begins_on_confirmation(self):
        m = Monitor()
        for n in range(5000, 6600, 50):
            self.assertIsNone(m.add(sample(n))["stop"])
        self.assertEqual(m.add(sample(6600))["stop"], 6600)
        for n in range(6650, 6900, 50):
            self.assertEqual(m.add(sample(n, mm=10))["best"], 5050)
        self.assertEqual(m.stop, 6600)

    def test_no_premature_stop_without_full_lock(self):
        m = Monitor()
        for n in range(5000, 9751, 50):
            r = m.add(sample(n, locks=19))
        self.assertIsNone(r["stop"])
        self.assertEqual(r["keep"], "")

    def test_real_improvement_requires_three_points(self):
        m = Monitor()
        for n in range(5000, 6550, 50):
            m.add(sample(n))
        m.add(sample(6550, mm=90))
        self.assertEqual(m.add(sample(6600, mm=90))["stop"], 6600)
        m = Monitor()
        for n in range(5000, 6650, 50):
            m.add(sample(n, mm=90 if n >= 6500 else 100))
        self.assertIsNone(m.stop)
        self.assertEqual(m.incumbent["center"], 6550)

    def test_worst_direction_and_separation(self):
        rows = [sample(n) for n in range(5000, 5650, 50)]
        rows[0]["downhill_p90_mm"] = 125
        rows[1]["uphill_locked"] = 18
        first = score(rows[:3])
        self.assertEqual((first["locks"], first["p90_mm"]), (18, 125))
        self.assertLess(rank(first), rank(score([rows[4]])))
        chosen = shortlist([score(rows[k : k + 3]) for k in range(len(rows) - 2)])
        self.assertEqual([w["center"] for w in chosen], [5150, 5350, 5550])


if __name__ == "__main__":
    unittest.main()
