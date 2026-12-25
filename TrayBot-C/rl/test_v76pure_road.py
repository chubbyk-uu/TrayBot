"""验证 1b 入口、奖励分组和固定球评测的共同参考。"""

import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np
import torch
from v76 import RoadTransition
from v76pure_train import Head, road_init, value_groups
from v76pure_road import steer
from v76pure_sample import CHASSIS


class RoadChecks(unittest.TestCase):
    def test_group_residual(self):
        specs = [{"group": g} for g in ("park", "single", "single")]
        y = np.arange(9).reshape(3, 3)
        end = np.eye(3) * np.array([1, 2, 3])
        park, single = value_groups(specs, {"end": end}, 2*y, y)
        self.assertEqual(park["failures"], 0)
        self.assertEqual(single["failures"], 2)
        self.assertEqual(single["terminal_error"], 12)
        self.assertEqual(single["n"], 6)
        self.assertEqual(single["err"], 33)
        self.assertEqual(single["err2"], sum(i*i for i in range(3, 9)))

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA")
    def test_road_start(self):
        head = Head(True, 2e-4)
        weights = np.load("reference/rl-v76/pure/flat/ema.npy")
        self.assertEqual(weights.shape, (CHASSIS,))
        with TemporaryDirectory() as folder:
            p = Path(folder) / "source.npy"
            for invalid in (np.append(weights, np.float32(1)), np.full_like(weights, np.nan)):
                np.save(p, invalid)
                with self.assertRaises(ValueError):
                    road_init(head, p)
            np.save(p, weights)
            road_init(head, p)
        np.testing.assert_array_equal(weights, head.model.export())
        stage = RoadTransition(2e-4)
        for n in range(51):
            active = stage.prepare(n, head.model, head.opt)
            self.assertEqual(active, n == 50)
            self.assertTrue(all(p.requires_grad == active for p in head.params))
            self.assertEqual(head.opt.param_groups[0]["lr"], 2e-4/3 if active else 0.)

    def test_steering(self):
        w = np.load("reference/rl-v76/pure/flat/ema.npy")
        r = steer((w, False, 1.9, -2., 1030, "linear_density", True), pure=True)
        self.assertEqual(r["end"], "time")
        self.assertLess(r["speed_mae"], r["raw_v"])
        self.assertLess(r["yaw_mae"], r["raw_w"])


if __name__ == "__main__":
    unittest.main()
