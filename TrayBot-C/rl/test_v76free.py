"""自由球道路续训与等预算对照的防退步检查。"""
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
import numpy as np
import torch
from v76free_course import course, BATCHES
from v76free_train import make_heads, lr_at, TRAY_LR
from v76free_probe import BASE, SIGMA
from v76pure_course import QUOTA
from v76pure_sample import Sampler, inputs, metrics
from v76tray import frozen_chassis


class RoadTraining(unittest.TestCase):
    def test_coverage(self):
        from collections import Counter
        seen = set()
        for stage in BATCHES:
            specs = []
            for bank in range(BATCHES[stage]//50):
                level, group = course(stage, bank)
                self.assertEqual(len(group), 48)
                self.assertEqual(group, course(stage, bank)[1])
                if bank >= 10:
                    self.assertEqual(level, 1)
                specs.extend(group)
                if bank % 5 == 4:
                    self.assertEqual(Counter(s["group"] for s in specs[-240:]), QUOTA["road"])
            for s in specs:
                self.assertNotIn(s["seed"], seen)
                seen.add(s["seed"])
                self.assertFalse(s["fixed"])
                self.assertEqual(s["deck"], "learned")
            for task in ("turn", "brake", "straight", "slalom"):
                designs = {(s["height"], s["mode"]) for s in specs
                           if s["task"] == task and s["speed"] >= 2.95 and s["group"] == "script"}
                self.assertEqual(len(designs), 10)
            for kind in ("step", "groove", "pit"):
                self.assertEqual({s["side"] for s in specs if s["kind"] == kind},
                                 {"both", "left", "right"})

    def test_checkpoint_pair(self):
        from v76free_eval import actors
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            np.save(root/"ema.npy", np.load(BASE/"ema.npy"))
            with self.assertRaises(ValueError):
                actors(root, "ema", True)
            w, _ = actors(root, "ema", False)
            np.testing.assert_array_equal(w, frozen_chassis())
            np.save(root/"chassis-ema.npy", w)
            with self.assertRaises(ValueError):
                actors(root, "ema", False)
            np.testing.assert_array_equal(w, actors(root, "ema", True)[0])

    def test_schedule(self):
        for total in BATCHES.values():
            self.assertAlmostEqual(lr_at(51, total, TRAY_LR), TRAY_LR/3)
            self.assertAlmostEqual(lr_at(100, total, TRAY_LR), TRAY_LR)
            self.assertAlmostEqual(lr_at(total, total, TRAY_LR), TRAY_LR/8)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA")
    def test_branches(self):
        from v7 import init
        from v76free_train import branch_heads, ROAD
        from v76pure_train import Trainer
        from v76pure_sample import exploration_std
        init(1654100000)
        a, = branch_heads("frozen")
        critic = Trainer([a]).value.model
        init(1654100000)
        wheel, b = branch_heads("joint")
        other = Trainer([wheel,b]).value.model
        for p, q in zip(critic.parameters(),other.parameters(),strict=True):
            self.assertTrue(torch.equal(p,q))
        np.testing.assert_array_equal(a.model.export(),b.model.export())
        np.testing.assert_array_equal(a.model.export(),np.load(ROAD/"ema.npy"))
        np.testing.assert_array_equal(wheel.model.export(),frozen_chassis())
        std=exploration_std(wheel.model,torch.ones(2,device="cuda"),wheels=True)
        np.testing.assert_array_equal(a.frozen_std,std.detach().cpu())
        x=torch.randn(16,200,device="cuda",requires_grad=True)
        b.model(x).square().mean().backward()
        self.assertIsNone(x.grad)
        self.assertTrue(all(p.grad is None for p in wheel.params))

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA")
    def test_pair(self):
        h, = make_heads()
        tray = np.load(BASE/"ema.npy")
        np.testing.assert_array_equal(tray, h.model.export())
        np.testing.assert_allclose(h.model.log_std.detach().exp().cpu(), np.array(SIGMA)*.5, rtol=1e-6)
        specs = course("2b", 10, 9)[1]
        specs = [next(s for s in specs if s["group"] == g) for g in ("manual", "single", "combined")]
        w = frozen_chassis()
        rows = Sampler(specs).collect(w, tray, count=400, bank_end=True)
        np.testing.assert_array_equal(rows, Sampler(specs).collect(w, h.model.export(), count=400, bank_end=True))
        x = inputs(rows)
        np.testing.assert_array_equal(x["mean"], x["action"])
        np.testing.assert_array_equal(x["tray"][..., 27:29], x["wheel"])
        self.assertTrue((metrics(rows)["end"][:, -1] > 0).all())
