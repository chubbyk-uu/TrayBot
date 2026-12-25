"""单种子联合训练的样本分配、门槛、早期有效到达和概率比。"""
import unittest
from collections import Counter

import numpy as np
from v76joint_course import BANKS, QUOTA, RAMP, limits, plan
from v76pure_sample import Sampler, metrics
from v76pure_train import BANK, SEED, Head, init, schedule, train


class JointChecks(unittest.TestCase):
    def test_schedule(self):
        self.assertEqual(BANKS*BANK*6144, 59904000)
        self.assertEqual(schedule("joint", 2251), (45, 1, False))
        self.assertEqual(schedule("joint", 9750), (194, 1, True))
        np.testing.assert_allclose(limits(1500), [.19, .28])
        np.testing.assert_allclose(limits(8000), [.045, .065])
        self.assertTrue(np.all(np.diff([limits(i) for i in range(1, 9751)], axis=0) <= 0))
        with self.assertRaises(ValueError):
            train(None, road_from="old", joint=True)
        init(SEED)
        np.testing.assert_array_equal(Head(True, .0002).model.export(),
                                      np.load("reference/rl-v76/pure/flat/initial.npy"))

    def test_joint(self):
        seeds, full = set(), []
        for b in range(BANKS):
            specs = plan(b)
            self.assertEqual(Counter(s["group"] for s in specs), QUOTA)
            self.assertTrue(all(s["fixed"] for s in specs))
            self.assertTrue(any(s["task"] == "hold" for s in specs))
            self.assertTrue(any(s["task"] == "restart" for s in specs))
            self.assertTrue(any(s["kind"] == "groove" and s["sharp"] for s in specs))
            pair = next(s for s in specs if "pair" in s)
            hit = next(s for s in specs if s["seed"] == pair["pair"])
            self.assertEqual(pair, dict(hit, seed=pair["seed"], push=[0., 0.],
                                        task="unforced", pair=hit["seed"]))
            seeds.update(s["seed"] for s in specs)
            if b >= RAMP:
                full.extend(specs)
        self.assertEqual(len(seeds), 48*BANKS)
        self.assertTrue(seeds.isdisjoint(s["seed"] for s in plan(0, 9)))
        for kind in ("uphill", "route"):
            cases = [s for s in full if s["task"] == kind and s["grade"] >= 12
                     and 1.2 <= s["speed"] < 1.8]
            self.assertEqual(len({(s["height"], s["mode"]) for s in cases}), 10)
        for side in ("left", "right"):
            lengths = [s["length"] for s in full if s["task"] == "groove" and s["sharp"]
                       and s["speed"] >= 2.5 and s["side"] == side]
            self.assertLess(min(lengths), .16)
            self.assertGreater(max(lengths), .27)
        for task in ("turn", "straight", "brake"):
            self.assertEqual(len({(s["height"], s["mode"]) for s in full
                                  if s["task"] == task and s["speed"] >= 2.8}), 10)
        self.assertEqual({(s["source"], s["sport"]) for s in full if s.get("source")},
                         {(k, v) for k in ("command", "axes") for v in (True, False)})

    def test_exposure(self):
        # Independent stream and archived actor are only used for the reachability test.
        specs = plan(0, 9)
        w = np.load("reference/rl-v76/pure/flat/ema.npy")
        m = metrics(Sampler(specs).collect(w, count=800))
        for group in ("slope", "edge"):
            ids = [i for i, s in enumerate(specs) if s["group"] == group]
            self.assertGreaterEqual(m["front"][ids, :760].any(axis=1).sum(), 7)
        self.assertTrue(m["push"][:, :100].any())


class EventChecks(unittest.TestCase):
    def test_windows(self):
        from v76joint_eval import event
        for k in (1, 2):
            x = np.zeros((6000*k, 44))
            x[:, 10] = (np.arange(len(x))/k >= 4000)*3
            x[:, 6] = 1.5
            x[4000*k:4400*k, 6] = 1.
            x[4400*k:5200*k, 6] = 1.75
            slope = {}
            event(slope, x, dict(kind="uphill", speed=1.5), k == 2)
            self.assertEqual(slope["event_ms"], 4000)
            self.assertEqual([slope[f"speed{i}"] for i in range(3)], [.5, .25, 0.])
            x[:, 29:31] = 50
            x[0, 29] = 0
            x[4200*k, 30] = 0
            x[:, 7] = -1.
            x[:, 11] = .125
            x[5700*k-1, 11] = -.625
            spec = dict(kind="step", start=2.9, speed=1.6)
            row = {}
            event(row, x, spec, k == 2)
            self.assertEqual(row["event_ms"], 4200)
            self.assertAlmostEqual(row["heading400"], .4)
            self.assertAlmostEqual(row["lateral1500"], .75)
            event(row, x[:4500*k], spec, k == 2)
            self.assertIsNone(row["heading400"])
            self.assertIsNone(row["lateral1500"])
            event(row, x[:3800*k], spec, k == 2)
            self.assertIsNone(row["event_ms"])
            self.assertFalse(row["reached"])


class EquivalentPark(unittest.TestCase):
    def test_identical_design(self):
        from v76joint_park import equivalent
        self.assertEqual(equivalent(), (875, 2.2))
