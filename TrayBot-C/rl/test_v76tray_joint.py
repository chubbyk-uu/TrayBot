"""核对混合托盘课程和实际采样分布。"""
from collections import Counter
import unittest

import numpy as np
import torch

from test_v76pure import plane
from v76 import Actor
from v76pure_sample import Sampler, exploration_std, inputs, metrics
from v76tray import frozen_chassis
from v76tray_joint import TOTAL, RAMP, SCALE, FLOOR, cap, plan


class MixedTray(unittest.TestCase):
    def test_schedule(self):
        self.assertAlmostEqual(cap(1), .04)
        self.assertAlmostEqual(cap(TOTAL), .015)
        seen, quota, designs, modes = set(), Counter(), set(), set()
        for bank in range(TOTAL // 50):
            specs = plan(bank)
            self.assertEqual(specs, plan(bank))
            self.assertEqual(len(specs), 48)
            self.assertEqual(sum(s["task"] == "hold" for s in specs), 5)
            self.assertEqual(len({s["group"] for s in specs}), 7)
            for s in specs:
                self.assertFalse(s["fixed"])
                self.assertEqual(s["deck"], "learned")
                self.assertNotIn(s["seed"], seen)
                seen.add(s["seed"])
                group = s["group"]
                quota["disturbance" if group == "arena" else group] += 1
                if group == "manual":
                    modes.add((s["task"], s["source"], s["sport"]))
                if group == "script" and bank >= RAMP and s["speed"] >= 2.95:
                    designs.add((s["task"], s["height"], s["mode"]))
                if group == "edge":
                    self.assertIn(s["kind"], ("step","groove","pit"))
                if group == "terrain":
                    self.assertIn(s["kind"], ("flat","route","uphill","downhill","wave","rough"))
            if bank % 5 == 4:
                self.assertEqual(quota, dict(park=48, script=60, manual=36, edge=36,
                                             terrain=36, disturbance=24))
                quota.clear()
        self.assertEqual(len(designs), 40)
        self.assertEqual(len(modes), 32)
        self.assertFalse(seen & {s["seed"] for b in (0,1) for s in plan(b,9)})

    def test_noise(self):
        specs = [plane(fixed=False, knots=[[0,0,0], [610,0,.3], [1000,1.,0]])]
        z = np.random.default_rng(177).standard_normal((1,240,4),dtype="f")
        w = frozen_chassis()
        t = np.load("reference/rl-v76/pure/tray-flat/ema.npy")
        base = [.009, .025]
        r, factors, sig = Sampler(specs).adaptive_tray(w,t,z,base,scale=SCALE,floor=FLOOR)
        np.testing.assert_array_equal(Sampler(specs).collect(w,t,noise=z*sig), r)
        np.testing.assert_array_equal(sig[..., :2], 0.)
        x = inputs(r)
        np.testing.assert_array_equal(x["mean"][..., :2], x["action"][..., :2])
        np.testing.assert_array_equal(x["wheel"], x["tray"][..., 27:29])
        self.assertEqual(factors[0, 30, 2], .5)
        self.assertEqual(factors[0, 31, 2], 1)
        self.assertEqual(factors[0, 200, 2], 1)
        self.assertEqual(metrics(r)["episode"][0,200], 1)
        np.testing.assert_allclose(sig[0,30,2:], [.006,.0125])
        actor = Actor(True)
        with torch.no_grad():
            actor.log_std.copy_(torch.tensor(base).log())
            got = exploration_std(actor, torch.tensor(factors[..., 2:]), wheels=False,
                                  tray_park_floor=FLOOR)
        np.testing.assert_allclose(got.numpy(), sig[...,2:], rtol=1e-6)
        with self.assertRaisesRegex(RuntimeError, "invalid parking exploration"):
            Sampler(specs).adaptive_tray(w,t,z,base,scale=1.1)

    def test_screen_alignment(self):
        from v76free_report import mixed_progress
        from v76pure_report import read
        from v76tray_park import BASE
        rows = [r for r in read(BASE/"scores.tsv.gz")
                if r["half"] == "False" and r["arm"] == "ema" and
                (r["group"] == "park" or
                 (r["group"] in ("M3","brake") and r["target"] == "3.0"))]
        screen = [dict(batch=b, **r) for b in (2,3) for r in rows]
        updates = [dict(tray_steps=i, tray_rejected=0, tray_halves=0,
                        parked_n=2000, pitch_std=.03, roll_std=.03) for i in (1,2,5)]
        a, b = mixed_progress(screen, updates)
        self.assertEqual((a["steps"], b["steps"]), (3,5))
        self.assertEqual((a["fast"], a["park"]), (10,5))
        with self.assertRaises(ValueError):
            list(mixed_progress(screen[:-1], updates))
