"""Residual-only policy tests. Never optimize or post-process the reference network."""
import unittest
from pathlib import Path

import numpy as np
import torch

from test_v76pure import plane, compare
from v7 import init
from v76pure_sample import CHASSIS, ROAD, Sampler, inputs, metrics, native
from v76pure_train import Head, RoadActor, Trainer, residual_terms

BASE = Path("reference/rl-v76/pure/flat/ema.npy")


class ResidualChecks(unittest.TestCase):
    def setUp(self):
        init(740)
        self.net = RoadActor(BASE)
        self.rng = np.random.default_rng(77)

    def test_layout_and_mirror(self):
        self.assertEqual(native.road_size, ROAD)
        with torch.no_grad():
            self.net.net[-1].weight.normal_(0., .04)
        w = self.net.export()
        spec = plane(speed=1.2, yaw=.4, maneuver="turn", seconds=12)
        rows = Sampler([spec]).collect(w, count=530)
        x = inputs(rows)
        obs = torch.from_numpy(x["chassis"])
        y = self.net(obs)
        torch.testing.assert_close(y * self.net.parity, self.net(obs[..., self.net.perm]*self.net.sign))
        np.testing.assert_allclose(y.detach().numpy(), x["mean"][..., :2], atol=2e-6)
        # A different hidden payload changes the physics, not the first actor observation.
        pair = Sampler([spec, dict(spec, challenge={"payload_kg": 1.})]).collect(w, count=1)
        np.testing.assert_array_equal(pair[0, 0, :134], pair[1, 0, :134])
        self.assertNotEqual(pair[0, 0, 143], pair[1, 0, 143])
        with self.assertRaises((RuntimeError, ValueError)):
            Sampler([spec]).collect(w[:-1])

    def test_hold_noise_and_feed(self):
        z = self.rng.normal(0, .08, (2, 160, 4)).astype("f")
        z[..., 2:] = 0
        specs = [plane(seconds=3.2), plane(speed=2.5, seconds=3.2)]
        w = self.net.export()
        before = Sampler(specs).collect(w, count=160)
        ref = metrics(before)["ref_v"][1]
        k = np.flatnonzero(ref > .4)[0]
        z[1,:k] = 0
        rows = Sampler(specs).collect(w, noise=z)
        x, m = inputs(rows), metrics(rows)
        enabled, cost = residual_terms(x, m)
        self.assertFalse(enabled[0].any())
        self.assertTrue(enabled[1].any())
        self.assertFalse(cost[~enabled].any())
        np.testing.assert_array_equal(x["action"], z)
        np.testing.assert_array_equal(x["state"][:,:k+1], inputs(before)["state"][:,:k+1])
        # At engagement, actual incremental goals update the next history frame.
        expected = -.5 * np.expm1(-25 * ref[k]**2) * z[1,k,:2]
        np.testing.assert_allclose(x["wheel"][1,k]-inputs(before)["wheel"][1,k], expected, atol=2e-6)
        np.testing.assert_array_equal(x["wheel"][:,:-1], x["chassis"][:,1:,17:19])
        np.testing.assert_array_equal(m["v"][0], metrics(before)["v"][0])
        self.assertTrue(np.any(m["v"][1]!=metrics(before)["v"][1]))

    def test_stick(self):
        with torch.no_grad():
            self.net.net[-1].weight.normal_(0., .002)
        cmd = np.zeros((600, 2))
        cmd[81:301] = [.7, -.35]
        cmd[301:410] = [-.35, .25]
        for half in (False, True):
            compare(self.net.export(), cmd, False, half)

    @unittest.skipUnless(torch.cuda.is_available(), "GPU")
    def test_update(self):
        h = Head(True, 1e-5, BASE)
        trainer = Trainer([h])
        specs = [dict(plane(speed=v, seconds=6), task="straight", group="script") for v in (0., 1.2)]
        scale = np.ones((2, 1, 4), "f")
        std = trainer.sigma(scale)
        w = h.model.export()
        noise = self.rng.standard_normal((2, 256, 4), dtype="f") * std
        rows = Sampler(specs).collect(w, noise=noise)
        result = trainer.update(specs, rows, scale, std)
        self.assertGreater(result["all_n"], 0)
        self.assertLess(result["all_n"], 256)
        self.assertEqual(result["parked_n"], 0)
        self.assertLessEqual(result["chassis_all_kl"], .005)
        self.assertLess(result["chassis_ratio_error"], 2e-4)
        current = h.model.export()
        np.testing.assert_array_equal(current[:CHASSIS], np.load(BASE))
        self.assertTrue((w[CHASSIS:] != current[CHASSIS:]).any())


if __name__ == "__main__":
    unittest.main()
