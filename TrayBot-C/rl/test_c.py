"""原生执行器、观测镜像、训练专用输入和闭环回放的回归测试。"""
import math
import tempfile
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import torch

from batch import Batch
from batch_c import CAPS, CHANNELS, INPUTS, PRIV, ROOT, SIZE, PolicyC, Sample, curriculum, native, scenarios
from ppo_c import Agent, SymmetricMLP, export, log_prob, reward


class TestC(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        (ROOT/"run").mkdir(exist_ok=True)
        cls.zero = PolicyC(np.zeros(SIZE, "f"))
        cls.step = scenarios("test", 910732, 1, start=237)[0]

    def test_bank(self):
        for yaw in [-2., 0., 2.5]:
            q = Rotation.from_euler("ZYX", [yaw, .22, -.13]).as_quat(scalar_first=True)
            for sign in (1, -1):
                self.assertAlmostEqual(native.c_roll(sign*q), -.13)

    def test_identity(self):
        for case in (self.step, dict(kind="route", speed=1.2, length=6., grade=16., mm=20.,
                                     seed=0, lag_ms=2., half=True)):
            ref = Batch([case])
            base = Sample([case], record=True)
            new = Sample([case], self.zero, record=True)
            for key, value in ref.metrics[0].items():
                if key != "decisions":
                    self.assertEqual(new.metrics[0][key], value, key)
            self.assertEqual(new.metrics, base.metrics)
            self.assertEqual(new.trace.tobytes(), base.trace.tobytes())
            np.testing.assert_array_equal(new.delivered2, 0.)
            np.testing.assert_array_equal(np.diff(new.trace[:, 0]), 500 if case.get("half") else 1000)
            self.assertEqual(len(new.trace), 32000 if case.get("half") else 16000)
            x = new.obs[0, :, -CHANNELS:]
            stride = 20 if case.get("half") else 10
            req = new.trace[::stride, 1:5]
            np.testing.assert_allclose(x[:, 36:40], np.clip(req/[8,8,4,4], -4,4), atol=1e-6)
            self.assertGreater(np.max(abs(x[:, 40:42])), 0.)

    def test_decrease_and_hold(self):
        case = scenarios("test", 910732, 1, start=117)[0]
        for sign in [-1, 1]:
            w = self.zero.weights.copy()
            w[-4:-2] = sign*.3
            b = Sample([case], PolicyC(w), record=True)
            b.validate()
            t = b.trace
            u, clip, applied = t[:, 1:3], t[:, 5:7], t[:, 21:23]
            delta = b.delta[0, t[:, 0].astype(int)//10000, :2]
            np.testing.assert_allclose(t[:, 9:11], np.where(delta == 0, u, clip+delta), atol=1e-8)
            mask = (np.abs(u) > np.abs(clip)+.8) & (abs(clip)>.8) & (u>0)
            self.assertGreater(mask.sum(), 10)
            if sign < 0:
                self.assertTrue(((abs(clip)<7.999) & mask).any())
                np.testing.assert_allclose((applied-clip)[mask], delta[mask], atol=1e-8)
            else:
                np.testing.assert_allclose((applied-clip)[mask], 0., atol=1e-8)
            self.assertLessEqual(abs(applied).max(), 8.)
            np.testing.assert_array_equal(b.obs[0, 1:, -4:][b.mask[0, 1:]],
                                          (b.delta[0, :-1]/CAPS)[b.mask[0, 1:]])

    def test_mirrors_and_privilege(self):
        torch.manual_seed(14)
        actor, critic = SymmetricMLP(), SymmetricMLP(True)
        for net, n in [(actor, INPUTS), (critic, INPUTS+PRIV)]:
            torch.nn.init.normal_(net.net[-1].weight, std=.04)
            x = torch.randn(16, n)
            torch.testing.assert_close(net.reflect(net.reflect(x)), x)
            y = net(x)
            expected = y if net.critic else y[:, [1,0,2,3]]*net.directions
            torch.testing.assert_close(net(net.reflect(x)), expected)
        b = Sample([self.step], PolicyC(export(actor)), short=True)
        obs = torch.from_numpy(b.obs[b.mask])
        mu = actor(obs).detach().numpy()
        np.testing.assert_allclose(mu, b.mean[b.mask], atol=2e-6)
        b.priv.fill(float("nan"))
        np.testing.assert_array_equal(mu, actor(obs).detach().numpy())
        self.assertIsNone(b.metrics[0]["pass"])

    def test_exploration_and_replay(self):
        torch.manual_seed(7)
        agent = Agent("cpu")
        cases = curriculum(80, 0, 3)
        noise = np.random.default_rng(7).standard_normal((3, 700, 4), dtype=np.float32)*agent.sigma()
        b = Sample(cases, self.zero, noise=noise, short=True, jobs=3)
        b.validate()
        first = agent.actor.net[0].weight.detach().clone()
        stats = agent.update(b, CAPS)
        self.assertTrue(math.isfinite(stats["kl"]))
        self.assertFalse(torch.equal(first, agent.actor.net[0].weight))
        self.assertEqual(stats["sigma"][0], stats["sigma"][1])
        self.assertTrue(all(.04 <= s <= .5 for s in stats["sigma"]))
        with tempfile.TemporaryDirectory(dir=ROOT/"run") as folder:
            path = Path(folder)/"c.npz"
            policy = PolicyC(export(agent.actor), 200, (2., 2., .02, .02), True)
            policy.save(path)
            a = Sample(cases, policy, short=True)
            c = Sample(cases, PolicyC.load(path), short=True, jobs=3)
            self.assertEqual(a.metrics, c.metrics)
            np.testing.assert_array_equal(a._data, c._data)
            np.testing.assert_array_equal(a.obs[:, 0, :-CHANNELS], 0.)
            self.assertEqual(a.mask.shape[1], 1400)
            self.assertEqual(a.delivered2[:, :, 2:].max(), 0.)

    def test_noise_density_and_returns(self):
        x, mu, std = torch.randn(3, 4), torch.randn(3, 4), torch.rand(4)+.1
        y = torch.distributions.Normal(mu, std).log_prob(x).sum(-1)
        torch.testing.assert_close(log_prob(x, mu, std)-2*math.log(2*math.pi), y)
        failed = dict(kind="step", seed=3, speed=2.9, sharp=True, side="left", mm=145.)
        b = Sample([dict(kind="flat", seed=0, speed=1.), failed], self.zero, short=True)
        r = reward(b, CAPS)
        self.assertFalse(b.failed[0])
        self.assertTrue(b.failed[1])
        self.assertLess(r[1, b.mask[1]][-1], -49.)
        self.assertGreater(r[0].sum(), r[1].sum())
        np.testing.assert_array_equal(r[~b.mask], 0.)

    def test_stream(self):
        s = curriculum(20261223, 0, 48)
        self.assertEqual(s[5:17], curriculum(20261223, 5, 12))
        self.assertEqual(len(set(x["seed"] for x in s)), 48)
        self.assertEqual(sum(x["kind"] in ("flat", "wave", "uphill", "downhill") for x in s), 12)
        self.assertTrue(set(x["seed"] for x in s).isdisjoint(x["seed"] for x in scenarios("dev",81021,48)))


if __name__ == "__main__":
    unittest.main()
