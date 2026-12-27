"""V8-2R 采样密度、温度、跨环回放和三步目标的独立检查。"""

import unittest

import numpy as np
import torch
import v8_bench
import v8_sac as sac
import v8r
from v7 import init
from v8_course import plan
from v76pure_sample import Sampler


def native_batch():
    init(v8_bench.PROBE)
    net = sac.Policy()
    noise = np.random.default_rng(801).standard_normal((48, 128, 4), dtype="f")
    rows, e = sac.sample(Sampler(plan(0, smoke=True)), net.native(), noise, sac.bounds(1))
    return net, rows, e


class Revised(unittest.TestCase):
    def test_density(self):
        net, rows, e = native_batch()
        data = v8r.pack(rows, e, 1)
        np.testing.assert_array_equal(data[:, : sac.WIDTH], sac.pack(rows, e, 1))
        x = torch.from_numpy(data)
        mu, ls = net.parameters_at(x[:, : sac.OBS], x[:, sac.R + 2], torch.from_numpy(sac.bounds(1)))
        ratio = (sac.log_prob(x[:, v8r.RAW : v8r.RAW + 2], mu, ls) - x[:, -1]).exp()
        err = float(abs(ratio.detach() - 1).max())
        print("native behavior ratio max err", err)
        self.assertLess(err, 2e-4)
        seq = x.reshape(48, 128, -1).transpose(0, 1)
        live = v8r.links(seq)
        self.assertTrue(torch.equal(live, seq[:-1, :, sac.R + 1] == 0))
        self.assertTrue(torch.equal(seq[:-1, :, sac.STATE : sac.A][live], seq[1:, :, : sac.STATE][live]))
        self.assertTrue(torch.equal(seq[:-1, :, sac.R + 3][live], seq[1:, :, sac.R + 2][live]))

    def test_rollover(self):
        pool = v8r.Replay(5, device="cpu")

        def make(t):
            x = np.zeros((len(t), v8r.WIDTH), "f")
            x[:, sac.TAG + 3] = t
            return x

        pool.add(make([1, 2, 3, 4]))
        self.assertEqual(pool.sequence(torch.tensor([3]))[:, 0, sac.TAG + 3].tolist(), [4, 1, 2])
        pool.add(make([5, 6, 7]))
        seq = pool.sequence(torch.tensor([4, 1]))
        self.assertEqual(v8r.links(seq).tolist(), [[True, False], [True, True]])
        for field in range(3):
            changed = seq.clone()
            changed[1, 0, sac.TAG + field] += 1
            self.assertFalse(v8r.links(changed)[:, 0].any())
        for end in (1, 2):
            seq[0, 0, sac.R + 1] = end
            self.assertFalse(v8r.links(seq)[0, 0])

    def test_retrace(self):
        one = torch.tensor([[1.0, 1.0, 1.0, 1.0], [3.0, 3.0, 3.0, 3.0], [7.0, 7.0, 7.0, 7.0]])
        actual = torch.ones(2, 4)
        ratios = torch.tensor([[0.5, 2.0, 0.1, 0.1], [0.5, 5.0, 1.0, 1.0]])
        valid = torch.tensor([[True, True, False, True], [True, True, True, False]])
        y, _, _ = v8r.retrace(one, actual, ratios.log(), valid)
        d = sac.GAMMA * v8r.LAMBDA
        torch.testing.assert_close(
            y, torch.tensor([1 + d + 1.5 * d * d, 1 + 2 * d + 6 * d * d, 1, 1 + 0.2 * d])
        )
        y, _, _ = v8r.retrace(one, actual, torch.full_like(ratios, 1000), valid)
        self.assertTrue(torch.isfinite(y).all())

    def test_dual(self):
        net = v8r.SAC(device="cpu")
        g = torch.tensor([0.0, 1.0, 1.0])
        net.dual(g, torch.tensor([-0.5, 0.3, 0.5])).backward()
        torch.testing.assert_close(net.log_alpha.grad, torch.tensor([0.5, -0.4]))
        net.log_alpha.data.copy_(torch.tensor([0.01, 0.05]).log())
        torch.testing.assert_close(net.temperature(torch.tensor([0.5])), torch.tensor([0.03]))
        torch.testing.assert_close(net.entropy_cost(g, -sac.entropy_target(g, net.b)), torch.zeros_like(g))
        self.assertTrue(torch.isfinite(net.dual(g * 0, g)))

    @unittest.skipUnless(torch.cuda.is_available(), "需要 CUDA")
    def test_graph(self):
        _, rows, e = native_batch()
        v8_bench.graph_check(v8r.pack(rows, e, 1), v8r)


if __name__ == "__main__":
    unittest.main()
