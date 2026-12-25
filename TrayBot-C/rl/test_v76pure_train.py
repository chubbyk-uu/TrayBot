"""训练循环的换场、分路停止与 Adam 回退测试。"""

import copy
import unittest
from unittest.mock import patch

import numpy as np
import torch
from v7 import gae, init
from v76 import Actor
from v76pure_ppo import RejectedStep, guarded_step, policy_mean
from v76pure_sample import STATE
from v76pure_sample import exploration_std
from v76pure_train import Head, Value, optimize, schedule


class TrainChecks(unittest.TestCase):
    def test_boundaries(self):
        for stage, last in (("1a", 1500), ("1b", 750), ("2a", 750)):
            self.assertEqual(schedule(stage, 1), (0, 0, False))
            self.assertEqual(schedule(stage, 50), (0, 0, True))
            self.assertEqual(schedule(stage, 51)[0], 1)
            self.assertLess(schedule(stage, last)[1], 1)
            self.assertEqual(schedule(stage, last + 1), (last // 50, 1.0, False))
        # End=1 bootstraps from this trajectory. A subsequent large reward
        # cannot enter either a truncated or a physically terminated return.
        adv, _ = gae(np.array([[1., 1., 1e5], [1., 1., 1e5]]),
                     np.array([[0, 1, 0], [0, 4, 0]]),
                     np.zeros((2, 3)), np.full((2, 3), 4.), gamma=.5, lam=1)
        np.testing.assert_allclose(adv[:, :2], [[4.5, 3], [3.5, 1]])

    def test_adam_restore(self):
        actor = Actor()
        obs = torch.zeros(4, 134)
        factor = torch.ones(4, 2)
        opt = torch.optim.Adam(actor.parameters(), lr=1e-4)
        bias = actor.net[-1].bias
        bias.grad = torch.ones_like(bias)
        opt.step()
        previous = copy.deepcopy(opt.state_dict())
        weights = actor.export().copy()
        mu = actor(obs).detach()
        sigma = exploration_std(actor, factor, wheels=True).detach()
        groups = [torch.ones(4)]
        opt.param_groups[0]["lr"] = 200.0
        with self.assertRaises(RejectedStep):
            guarded_step(actor, opt, obs, mu, mu, sigma, factor, groups, wheels=True)
        np.testing.assert_array_equal(actor.export(), weights)
        torch.testing.assert_close(opt.state_dict()["state"], previous["state"], atol=0, rtol=0)
        bias.grad.fill_(float("inf"))
        with self.assertRaises(FloatingPointError):
            guarded_step(actor, opt, obs, mu, mu, sigma, factor, groups, wheels=True)
        np.testing.assert_array_equal(actor.export(), weights)
        torch.testing.assert_close(opt.state_dict()["state"], previous["state"], atol=0, rtol=0)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA Graph")
    def test_ratio_precision(self):
        init(962)
        h = Head(True, 1e-8)
        n = 64
        obs = torch.randn(1, n, 134, device="cuda")
        scale = np.full((1, n, 4), .04, dtype="f")
        groups = [torch.ones(n, device="cuda") for _ in range(5)]
        advantage = torch.ones(n, device="cuda")

        def batch():
            sigma = exploration_std(h.model, torch.tensor(scale[..., :2], device="cuda"), wheels=True)
            mean = h.model(obs).detach().cpu().numpy()
            std = sigma.detach().cpu().numpy()
            return dict(chassis=obs.cpu().numpy(), mean=mean, action=mean + 2 * std), std

        def rounded(actor, x):
            y = policy_mean(actor, x)
            return y + 2e-6 if x.dtype == torch.float32 else y

        # A graph captured with the same shape must neither override the
        # high-precision update nor retain its gradients on the next step.
        for precise in (False, True, False):
            x, std = batch()
            with patch("v76pure_train.policy_mean", rounded if precise else policy_mean):
                h.prepare(x, scale, std)
                self.assertEqual(h.data[0].dtype, torch.float64 if precise else torch.float32)
                self.assertLess(h.stats["ratio_error"], 2e-4)
                h.step(slice(None), advantage, groups)
                self.assertEqual(h.stats["steps"], 1)
                self.assertLessEqual(h.last.max().item(), .005)
        x, std = batch()
        x["mean"][0, 0, 0] += .01
        with self.assertRaises(FloatingPointError):
            h.prepare(x, scale, std)
        x["mean"][0, 0, 0] = np.nan
        with self.assertRaises(FloatingPointError):
            h.prepare(x, scale, std)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA Graph")
    def test_split(self):
        # Same advantage for both heads, independent trust regions, no
        # replacement of stored conditioning observations after a wheel step.
        for slow, huge in ((0, False), (1, False), (0, True)):
            init(1650100000)
            heads = [Head(True, 1e-8), Head(False, 1e-8)]
            heads[slow].opt.param_groups[0]["lr"] = 1000 if huge else 0.01
            n = 128
            x = {"chassis": np.zeros((1, n, 134), "f"), "tray": np.zeros((1, n, 200), "f")}
            scale = np.ones((1, 1, 4), "f")
            sigma = np.array([[[0.19, 0.28, 0.04, 0.04]]], "f")
            x["mean"] = np.concatenate([
                h.model(torch.tensor(x[h.name], device="cuda")).detach().cpu().numpy()
                for h in heads
            ], axis=-1)
            x["action"] = x["mean"] + sigma
            groups = [torch.ones(n, device="cuda") for _ in range(5)]
            for h in heads:
                h.prepare(x, scale, sigma)
            value = Value()
            state = torch.zeros(n, STATE, device="cuda")
            target = torch.ones(n, device="cuda")
            optimize(heads, value, state, target, target, groups, {})
            self.assertTrue(heads[slow].stopped)
            self.assertEqual(len(heads[slow].logs), 1)
            self.assertEqual(heads[slow].stats["rejected"], int(huge))
            self.assertEqual(heads[1-slow].stats["steps"], 13)
            self.assertEqual(value.opt.state[value.params[0]]["step"].item(), 16)
            if huge:
                self.assertFalse(heads[slow].opt.state)


if __name__ == "__main__":
    unittest.main()
