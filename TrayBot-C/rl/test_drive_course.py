import unittest
from collections import Counter, defaultdict

import drive_course as c


class DriveCourseTest(unittest.TestCase):
    def test_coverage(self):
        seen = defaultdict(set)
        seeds = set()
        for b in range(32):
            specs = c.plan(b, fixed=True, level=b / 31)
            self.assertEqual(Counter(s["group"] for s in specs), c.QUOTA)
            self.assertEqual({(s["height"], s["mode"]) for s in specs}, set(c.DESIGNS))
            for i, s in enumerate(specs):
                self.assertNotIn(s["seed"], seeds)
                self.assertLess(s["seed"], c.DEV)
                seeds.add(s["seed"])
                self.assertEqual(s["source"], "command")
                v, w = c.limits(s["sport"])
                last = -1
                self.assertEqual(s["knots"][0][0], 0)
                self.assertLessEqual(s["seconds"], 128)
                for t, speed, yaw in s["knots"]:
                    self.assertLess(last, t)
                    self.assertEqual(t % 10, 0)
                    self.assertLess(t, s["seconds"] * 1000)
                    self.assertLessEqual(abs(speed), v)
                    self.assertLessEqual(abs(yaw), w)
                    last = t
                seen[i].add(s["sport"])
                if s["kind"] == "arena":
                    self.assertEqual(sorted(s["station_order"]), [1, 2, 3, 4, 5])
                    if s["group"] == "edge":
                        depth = (10 if s["spawn"] == 8 else 5)*s["station_order"][0]
                        self.assertLessEqual(depth, 15)
        self.assertTrue(all(len(a) == 2 for a in seen.values()))

    def test_fixture_does_not_select_commands(self):
        fixed = c.plan(7, fixed=True)
        free = c.plan(7, fixed=False)
        self.assertEqual([dict(s, fixed=False, deck="learned") for s in fixed], free)
        self.assertEqual(free, c.plan(7, fixed=False))
        with self.assertRaises(ValueError):
            c.plan(-1, fixed=True)
