"""SAC 的概率、回放时序和训练/部署边界。测试不需要正式评测清单。"""

import math
import unittest
from collections import Counter

import numpy as np
import torch
import v8_sac as sac
from test_v76pure import plane
from v8_course import QUOTA, TOTAL, plan, schedule
from v76pure_reward import score
from v76pure_sample import EMPTY, Sampler, inputs, metrics


class Interface(unittest.TestCase):
    def setUp(self):
        torch.manual_seed(776)
        torch.set_num_threads(1)
        self.rng = np.random.default_rng(776)

    def test_window_return(self):
        from v8_bench import window_return

        r = torch.arange(1, 8).float().expand(2, -1).clone()
        end = torch.tensor([[0, 1, 0, 2, 1, 0, 0], [2, 0, 1, 0, 0, 1, 2]])
        cost = r * 0.3
        y = sac.bootstrap(r, end, r * 5, cost, 1.0)
        for h in (1, 2, 4, 7):
            v = window_return(r, end, cost, y, h)
            for k in range(2):
                for t in range(8 - h):
                    u = 0.0
                    for j in range(t, t + h):
                        stop = end[k, j] != 0 or j == t + h - 1
                        val = y[k, j] if stop else r[k, j]
                        u += sac.GAMMA ** (j - t) * (val - (cost[k, j] if j > t else 0))
                        if stop:
                            break
                    torch.testing.assert_close(v[k, t], u)
        self.assertEqual(float(v[1, 0]), 1.0)
        self.assertAlmostEqual(float(v[0, 0]), float(1 + sac.GAMMA * (y[0, 1] - cost[0, 1])), places=5)

    def test_squash(self):
        u = torch.tensor([[0.0, 0.0], [10.0, -10.0], [-20.0, 20.0], [20.0, 10.0]], requires_grad=True)
        mu, ls = torch.zeros_like(u), torch.zeros_like(u)
        y = sac.log_prob(u, mu, ls)
        grad = torch.autograd.grad(y.sum(), u)[0]
        # Independent double precision reference, no subtraction of two near-unit numbers.
        d = u.detach().double()
        ref = (
            -0.5 * d.square()
            - 0.5 * math.log(2 * math.pi)
            + math.log(2.0)
            + 2 * torch.log(torch.cosh(0.5 * d))
        ).sum(1)
        torch.testing.assert_close(y.double(), ref, rtol=2e-6, atol=2e-6)
        torch.testing.assert_close(grad.double(), -d + (0.5 * d).tanh(), rtol=2e-6, atol=2e-6)
        print(
            "logprob",
            (y.double() - ref).abs().max().item(),
            "gradient",
            (grad.double() + d - (0.5 * d).tanh()).abs().max().item(),
        )

    @torch.no_grad()
    def test_native(self):
        b = sac.bounds(2000)
        for free in (False, True):
            net = sac.Policy(free)
            net.spread.weight.uniform_(-0.15, 0.15)
            w = net.native()
            drive = sac.Policy().native()[0] if free else None
            specs = [
                plane(
                    fixed=not free,
                    seconds=2.0,
                    tilt=0.4,
                    half=h,
                    knots=[[0, 0, 0], [70, 1.2, 0.6], [790, 0, 0]],
                )
                for h in (False, True)
            ]
            eps = self.rng.standard_normal((2, 140, 4), dtype="f")
            data, extra = sac.sample(Sampler(specs), w, eps, b, frozen=drive)
            scaled = np.zeros_like(eps)
            axes = slice(2, 4) if free else slice(2)
            scaled[..., axes] = eps[..., axes] * extra[..., 2:4]
            r = Sampler(specs).collect(drive if free else w[0], w[0] if free else EMPTY, noise=scaled)
            np.testing.assert_array_equal(r, data)
            obs, nxt, raw = sac.transition(data, extra, free)
            self.assertEqual(obs.shape[-1], 238 if free else 172)
            x = torch.from_numpy(obs[..., :-38].reshape(280, -1))
            g = torch.from_numpy(extra[..., 0].flatten())
            noise = torch.from_numpy(eps[..., axes].reshape(280, 2))
            a, lp, mu, ls = net.draw(x, g, torch.from_numpy(b), noise)
            am, lm, mm, sm = net.draw(
                x[:, net.perm] * net.sign, g, torch.from_numpy(b), noise * net.parity
            )
            for one, two in ((am, a * net.parity), (lm, lp), (mm, mu * net.parity), (ls, sm)):
                torch.testing.assert_close(one, two, rtol=1e-5, atol=2e-5)
            k = inputs(data)
            err = np.max(abs(mu.numpy().reshape(2, 140, 2) - k["mean"][..., axes]))
            sigerr = np.max(abs(ls.exp().numpy().reshape(2, 140, 2) - extra[..., 2:4]))
            self.assertLess(err, 2e-5)
            self.assertLess(sigerr, 2e-6)
            np.testing.assert_allclose(a.numpy().reshape(2, 140, 2), np.tanh(0.5 * raw), atol=2e-5)
            obs2 = obs.copy()
            obs2[..., -38:] = self.rng.standard_normal(obs2[..., -38:].shape)
            other = net.draw(
                torch.from_numpy(obs2[..., :-38].reshape(280, -1)), g, torch.from_numpy(b), noise
            )
            self.assertTrue(torch.equal(other[0], a))
            q = sac.Twin(size=obs.shape[-1])
            self.assertEqual(q.one[0].in_features, 240 if free else 174)
            self.assertTrue(torch.isfinite(q(torch.from_numpy(obs.reshape(280, -1)), a)[0]).all())
            m = metrics(data)
            cont = m["end"][:, :-1] == 0
            np.testing.assert_array_equal(obs[:, 1:][cont], nxt[:, :-1][cont])
            np.testing.assert_array_equal(extra[:, 1:, 0][cont], extra[:, :-1, 1][cont])
            self.assertTrue((extra[..., 0] == 0).any() and (extra[..., 0] == 1).any())
            if free:
                np.testing.assert_allclose(k["tray"][..., 27:29], k["wheel"], atol=1e-6)
                slew = 0.48 * np.linalg.norm(np.tanh(0.5 * raw) - k["tray"][..., 17:19], axis=-1)
                np.testing.assert_allclose(slew, m["tray_slew"], atol=1e-6)
            else:
                v = m["ref_v"] / 0.125
                enc = 10 * k["chassis"][..., 4:6] + v[..., None]
                c, d = np.tanh(0.5 * raw).transpose(2, 0, 1)
                goal = np.clip(enc + 12 * np.stack([c - d, c + d], axis=-1), -42.0, 42.0)
                np.testing.assert_allclose(goal, k["target"][..., :2], atol=1e-5)
                packed = sac.pack(data, extra, 42)
                np.testing.assert_array_equal(packed[:, sac.R], score(data).flatten())
                np.testing.assert_array_equal(packed[:, sac.PHYSICAL + 2 :], k["target"].reshape(-1, 4))
            print(
                "tray" if free else "chassis",
                "max_mu",
                err,
                "max_sigma",
                sigerr,
                "mirror",
                float((lm - lp).abs().max()),
                "continuous",
                int(cont.sum()),
            )

    def test_boundaries(self):
        for free in (False, True):
            w = sac.Policy(free).native()
            # Nonzero wheel action, nonzero feed, changing observations at t=0.1 s.
            drive = sac.Policy().native()[0] if free else None
            b = sac.bounds(1)

            def take(p, n, cut=False):
                eps = np.full((1, n, 4), 0.5, "f")
                return sac.sample(p, w, eps, b, cut, drive)

            specs = [plane(fixed=not free, seconds=0.1)]
            rows, ex = take(Sampler(specs), 6)
            s, after, _ = sac.transition(rows, ex, free)
            m = metrics(rows)
            np.testing.assert_array_equal(m["end"][0], [0, 0, 0, 0, 1, 0])
            self.assertEqual(m["age"][0, 5], 1)
            pool = Sampler([dict(specs[0], seconds=1.0)])
            p, px = take(pool, 3)
            z, zx = take(pool, 2, True)
            t, tx = take(pool, 1)
            self.assertEqual(metrics(z)["end"][0, -1], 1.0)
            np.testing.assert_array_equal(
                sac.transition(p, px, free)[1][0, -1], sac.transition(z, zx, free)[0][0, 0]
            )
            np.testing.assert_array_equal(
                sac.transition(z, zx, free)[1][0, -1], sac.transition(t, tx, free)[0][0, 0]
            )
            # Normalized episode time differs by design when we extend the time limit.
            check = np.arange(s.shape[-1]) != s.shape[-1] - 38 + 19
            np.testing.assert_array_equal(
                after[0, 4, check], sac.transition(t, tx, free)[0][0, 0, check]
            )
            self.assertFalse(np.array_equal(after[0, 4], s[0, 5]))
            if free:
                self.assertTrue(np.any(after[0, 4, 27:29] != 0))
            # Force a genuine early termination, then verify next-state masking.
            large = np.full((1, 80, 4), 80.0, "f")
            e, j = sac.sample(Sampler([plane(fixed=not free, tilt=25)]), w, large, b, frozen=drive)
            fail = metrics(e)["end"] > 1
            self.assertTrue(fail.any())
            np.testing.assert_array_equal(sac.transition(e, j, free)[1][fail], 0)
            self.assertTrue((score(e, free)[fail] < -6).all())
            print("physical/time/reset", free, int(fail.sum()), float(metrics(e)["dt"][fail].min()))
        v = torch.tensor([1.0, 2.0, 3.0])
        y = sac.bootstrap(v, torch.tensor([0, 1, 4]), v * 2, -v, 0.25)
        torch.testing.assert_close(y, torch.tensor([1 + 0.99 * 2.25, 2 + 0.99 * 4.5, 3.0]))

    def test_fifo(self):
        r = sac.Replay(10, device="cpu")
        for i in range(3):
            a = np.ones((4, sac.WIDTH), "f") * np.arange(i * 4, i * 4 + 4, dtype="f")[:, None]
            r.add(a)
        self.assertEqual((r.count, r.cursor), (10, 2))
        self.assertEqual(sorted(r.data[:, 0].tolist()), list(range(2, 12)))
        self.assertEqual(r.draw(32).shape, (32, sac.WIDTH))

    def test_schedule(self):
        for j, n in zip([1, 500, 950, 1500, 1501, 1550, 1850], [0, 9, 18, 29, 30, 30, 30]):
            self.assertEqual(schedule(j)[1], n / 30)
        np.testing.assert_allclose(sac.rates(5850), sac.rates(1))
        np.testing.assert_allclose(sac.rates(TOTAL), sac.rates(1) * 0.2, rtol=1e-6)
        for j in (0, 1, 30, 172, 194):
            cases = plan(j)
            self.assertEqual(Counter(r["group"] for r in cases), QUOTA)
            self.assertEqual(cases, plan(j))
            self.assertEqual(len({r["seed"] for r in cases}), 48)
            self.assertTrue(all(r["fixed"] for r in cases))
            self.assertEqual({s["kind"] for s in cases if s["seconds"] == 40}, {"uphill", "downhill"})


if __name__ == "__main__":
    unittest.main()
