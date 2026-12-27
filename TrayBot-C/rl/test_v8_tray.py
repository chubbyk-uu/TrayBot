"""V8-4 SAC 的观测、切换、回放和奖励检查。"""

import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch
import v8_sac as sac
import v8_tray as tr
import v8r
from test_v76pure import plane
from v7 import init
from v8_stop import parent, restore, snapshot
from v76pure_reward import score
from v76pure_sample import SPLIT_TRAY, Sampler, inputs, metrics


class Tray(unittest.TestCase):
    def setUp(self):
        init(2021)
        self.rng = np.random.default_rng(2021)
        self.drive = parent(8050)
        self.spec = plane(fixed=False, deck="learned", seconds=2.4, speed=0.3)
        self.actor = tr.Split()
        self.b = tr.bounds(1)
        with torch.no_grad():
            self.actor.park.spread.bias.fill_(-1)
            self.actor.park.net[-1].bias[0] = 0.001

    def rollout(self):
        noise = self.rng.standard_normal((1, 125, 4), dtype="f")
        noise[0, :10, 2:] = 0
        rows, extra = sac.sample(
            Sampler([self.spec]), self.actor.native(), noise, self.b, frozen=self.drive
        )
        np.testing.assert_array_equal(
            inputs(rows)["action"][..., :2], inputs(rows)["mean"][..., :2]
        )
        return rows, extra

    def test_late_latch(self):
        from v8_tray_eval import collapsed

        self.assertFalse(collapsed(1500, {"complete": 69, "start": 0, "latched": 18}))
        self.assertTrue(collapsed(1500, {"complete": 69, "start": 0, "latched": 0}))
        self.assertTrue(collapsed(1000, {"complete": 0, "start": 18, "latched": 18}))

    def test_branch(self):
        rows, extra = self.rollout()
        x = inputs(rows)
        np.testing.assert_array_equal(x["tray"][..., 27:29], x["wheel"])
        np.testing.assert_array_equal(x["tray"][..., 199], x["chassis"][..., 127])
        np.testing.assert_array_equal(x["tray"][0, 8:11, 199], [0, 1, 1])
        self.assertEqual(extra[0, 0, 0], 0)
        self.assertEqual(extra[0, 101, 0], 1)
        self.assertEqual(x["tray"][0, 101, 199], 0)
        a = torch.from_numpy(x["tray"][0])
        g = torch.from_numpy(extra[0, :, 0])
        b = torch.from_numpy(self.b)
        net = self.actor.drive
        mu, ls = self.actor.parameters_at(a, g, b)
        mirrored, ls2 = self.actor.parameters_at(a[:, net.perm] * net.sign, g, b)
        torch.testing.assert_close(mu * net.parity, mirrored)
        torch.testing.assert_close(ls, ls2)
        torch.testing.assert_close(mu, torch.from_numpy(x["mean"][0, :, 2:]), atol=2e-6, rtol=0)
        torch.testing.assert_close(ls.exp(), torch.from_numpy(extra[0, :, 2:4]), atol=1e-7, rtol=0)
        mu[a[:, 199] == 1].sum().backward()
        self.assertTrue(all(p.grad is None or not p.grad.count_nonzero() for p in net.parameters()))

    def test_next(self):
        rows, extra = self.rollout()
        data = torch.from_numpy(tr.pack(rows, extra, 5))
        nxt = data[:, tr.STATE : tr.A]
        live = data[:-1, tr.R + 1] == 0
        torch.testing.assert_close(nxt[:-1][live], data[1:, : tr.STATE][live], atol=0, rtol=0)
        self.assertEqual(data[119, tr.R + 1], 1)
        self.assertFalse(torch.equal(nxt[119], data[120, : tr.STATE]))
        self.assertFalse(v8r.links(data[119:121, None, :], tr.R).item())
        mu, ls = self.actor.parameters_at(
            data[:, :200], data[:, tr.R + 2], torch.from_numpy(self.b)
        )
        lp = sac.log_prob(data[:, tr.RAW : -1], mu, ls)
        self.assertLess(float((lp.detach() - data[:, -1]).abs().max()), 2e-4)
        failure = Sampler([dict(self.spec, offset=[0.165, 0])])
        noise = np.zeros((1, 125, 4), "f")
        noise[..., 2] = 4
        r, e = sac.sample(failure, self.actor.native(), noise, self.b, frozen=self.drive)
        dead = metrics(r)["end"] > 1
        self.assertTrue(dead.any())
        self.assertFalse(e[dead, 4:].any())

    def test_physics(self):
        w = np.zeros(SPLIT_TRAY, "f")
        noise = np.zeros((4, 40, 4), "f")
        for i in range(4):
            noise[i, :4, 2 + i // 2] = 0.08 * (-1) ** i
        rows = Sampler([self.spec] * 4).collect(self.drive, w, noise)
        m = metrics(rows)
        self.assertGreater(m["gp"][0, 4], m["gp"][1, 4])
        self.assertGreater(m["gr"][2, 4], m["gr"][3, 4])
        ball = inputs(rows)["tray"][:, 10, 19:21]
        self.assertGreater(ball[0, 0], ball[1, 0])
        self.assertLess(ball[2, 1], ball[3, 1])
        fixed = rows[:1, :1].repeat(4, axis=1)
        for key in ["ball_rms", "ball_peak"]:
            metrics(fixed)[key][:] = [0.005, 0.035, 0.070, 0.110]
        self.assertTrue((np.diff(score(fixed, True)) < 0).all())
        # Until optical delivery an offset changes the privileged state, not the tray observation.
        perturbed = Sampler([self.spec, dict(self.spec, offset=[0.012, 0])]).collect(
            self.drive, w, count=1
        )
        x = inputs(perturbed)
        np.testing.assert_array_equal(*x["tray"])
        self.assertFalse(np.array_equal(*x["state"]))

    def test_restore(self):
        net = tr.SAC(device="cpu")
        rows, extra = self.rollout()
        replay = tr.Replay(512, device="cpu")
        replay.add(tr.pack(rows, extra, 1))
        net.update(replay, 9, 2, 32)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "s.pt"
            snapshot(path, net, replay, net.actor.native()[0], self.rng, "test", 50)
            result = net.update(replay, 51, 2, 32)
            other = tr.SAC(device="cpu")
            pool, _, _ = restore(path, other, self.rng, tr.Replay)
            self.assertEqual(result, other.update(pool, 51, 2, 32))
            np.testing.assert_array_equal(net.actor.native()[0], other.actor.native()[0])
