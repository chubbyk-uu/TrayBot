import unittest
import numpy as np
from v5 import rollout, hard, CAPS


class TestHigh(unittest.TestCase):
    def test_transport(self):
        a = hard()[0]
        b = dict(a, spec=dict(a["spec"], mm=12))
        base = rollout([a, b], record=True)
        z = rollout([a, b], "active", record=True)
        self.assertEqual(base.rows, z.rows)
        self.assertTrue(np.array_equal(base.trace[:, :, :84], z.trace[:, :, :84]))
        # Changing a future obstacle cannot affect the policy before reaching it.
        self.assertTrue(np.array_equal(z.data[0, :500, :48], z.data[1, :500, :48]))
        self.assertFalse(np.array_equal(z.data[0, :500, 48:88], z.data[1, :500, 48:88]))
        pulse = dict(a, spec=dict(a["spec"], test_bias=(CAPS * 2).tolist()))
        for hz in (25, 50, 100):
            x = rollout([pulse], "pulse", hz, record=True).frames(0)
            self.assertTrue(np.allclose(x[5200, 25:28], CAPS))
            self.assertTrue(np.all(abs(np.diff(x[:, 25:28], axis=0)) <= CAPS * 0.1 + 1e-12))
            self.assertTrue(np.array_equal(x[:5000, :84], base.frames(0)[:5000, :84]))
            self.assertTrue((np.abs(x[:, 5:9]) <= [8.0, 8.0, 4.0, 4.0]).all())
            self.assertTrue((x[:, 15:17] == base.frames(0)[:, 15:17]).all())
            self.assertTrue(np.allclose(x[5500:, 25:28], 0))

    def test_reset_and_clock(self):
        from v5 import native
        from v5_reward import discount, rewards

        a = hard()[4]
        half = dict(a, spec=dict(a["spec"], half=True))
        w = np.zeros(native.high_size, "f")
        w[-3:] = (0.35, 0.2, 0.1)
        for case in (a, half):
            b = rollout([case], "gated", weights=w, record=True)
            x = b.frames(0)[:: 2 if case is half else 1]
            self.assertEqual(len(x), 16000)
            self.assertEqual(b.rows[0]["decisions"], 1600)
            self.assertTrue(np.allclose(x[:, 22:25].reshape(-1, 10, 3), x[::10, None, 22:25]))
            self.assertTrue(np.all(x[:5000, 22:28] == 0))
            self.assertTrue(np.any(x[5000:6000, 22:28] != 0))
            self.assertTrue(np.all(x[-100:, 22:28] == 0))
            self.assertTrue(np.all(x[:, 87] >= x[:, 85]))
            again = rollout([case], "gated", weights=w)
            np.testing.assert_array_equal(b.data, again.data)
            ret = rewards(b)
            self.assertTrue(np.isfinite(ret).all())
            self.assertTrue((ret[..., 1] == 0).all())
            self.assertTrue(np.allclose(ret[:, -1], discount(ret)[:, -1]))

    def test_likelihood(self):
        import torch
        from v5_net import Actor, log_ratio
        from torch.distributions import Normal

        torch.manual_seed(710)
        net = Actor()
        torch.nn.init.normal_(net.net[-1].weight, 0, 0.025)
        for rho in (0.0, 0.92):
            b = rollout(hard()[:2], "gated", weights=net.flat(), sigma=0.20, rho=rho, seed=1234)
            a = torch.tensor(b.data, dtype=torch.float64)
            x = a[:, :, :48].float()
            mu = net(x)
            self.assertTrue(torch.allclose(mu.double(), a[:, :, 88:91], atol=2e-6))
            self.assertTrue(torch.allclose(mu, net(x[:, :, net.perm] * net.sign) * net.flip, atol=1e-6))
            self.assertTrue(
                torch.equal(
                    a[:, :, 97:100][a[:, :, 41] == 0], torch.zeros_like(a[:, :, 97:100][a[:, :, 41] == 0])
                )
            )
            rng = np.random.default_rng(1234)
            white = torch.from_numpy(rng.standard_normal((2, 1600, 3), dtype="f"))
            mat = torch.from_numpy(rng.standard_normal((2, 80, 3, 4), dtype="f"))
            h = torch.cat((torch.ones_like(x[:, :, :1]), x[:, :, 39:42]), 2)
            shift = (
                (
                    mat.repeat_interleave(20, dim=1) * torch.nn.functional.normalize(h, dim=-1)[:, :, None, :]
                ).sum(-1)
                * rho
                * 0.20
            )
            self.assertTrue(torch.allclose(shift, a[:, :, 91:94].float(), atol=2e-6))
            std = 0.20 * np.sqrt(1 - rho**2)
            self.assertTrue(torch.allclose(mu + shift + std * white, a[:, :, 94:97].float(), atol=2e-6))

            def joint(m, a=a, std=std, mat=mat):
                return Normal(m + a[:, :, 91:94], std).log_prob(a[:, :, 94:97]).sum((1, 2)) + Normal(
                    0.0, 1.0
                ).log_prob(mat).sum((1, 2, 3))

            old = a[:, :, 88:91]
            new = old + 0.003
            self.assertTrue(
                torch.allclose(log_ratio(a, new, 0.2, rho).sum(1), joint(new) - joint(old), atol=1e-8)
            )


if __name__ == "__main__":
    unittest.main()
