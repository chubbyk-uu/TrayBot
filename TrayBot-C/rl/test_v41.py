import unittest
import numpy as np
import torch
from v41 import SPLIT, roads, steering, retain
from v41_gain import adjust
from v41_trim import shift
from v41_start import sample, fit
from v4 import baseline, actor
from manual import frozen, fingerprint


class Joint(unittest.TestCase):
    def test_split(self):
        self.assertEqual(list(SPLIT.values()), [300, 300, 150, 150, 100])
        seen = {c["sha256"] for c in frozen() if c["kind"] != "idle"}
        for j in range(3):
            for r in range(5):
                first = 85000000 + 100000 * j + 1000 * r
                cases = roads(first)
                self.assertEqual(len({c["spec"]["seed"] for c in cases}), 48)
                for i in range(48):
                    _, cmd = steering(first + 100 + i, "drive" if i < 32 else "sport")
                    sha = fingerprint(cmd)
                    self.assertNotIn(sha, seen)
                    seen.add(sha)

    def test_startup(self):
        w = baseline()
        x = sample(w)
        u = actor(w, "cpu")
        y = actor(fit(w, x), "cpu")
        self.assertLess(y(x).abs().max().item(), u(x).abs().max().item() * 0.1)
        a = torch.randn(128, 285)
        for j in range(6):
            a[:, 44 * j + 24 : 44 * j + 26] = 1.0
        torch.testing.assert_close(y(a), u(a), rtol=1e-5, atol=3e-6)

    def test_common_bias(self):
        w = baseline()
        tuned = shift(w, 0.001)
        self.assertEqual(np.count_nonzero(w != tuned), 2)
        x = torch.randn(50, 285)
        err = actor(tuned, "cpu").mean(x) - actor(w, "cpu").mean(x)
        np.testing.assert_allclose(err.detach(), np.tile([0.001, 0.001, 0, 0], (50, 1)), atol=1e-6)

    def test_gain(self):
        w = baseline()
        x = torch.randn(50, 285)
        modified = x.clone()
        modified[:, 278] *= 0.5
        y = actor(adjust(w, 0.5, True), "cpu")(x)
        torch.testing.assert_close(y, actor(w, "cpu")(modified))
        np.testing.assert_array_equal(adjust(w, 1.0), w)

    def test_retain(self):
        a = torch.zeros(10, 289)
        before = a.clone()
        net = actor(baseline(), "cpu")
        keep = retain(a, "sport", net, 0.8)
        torch.testing.assert_close(before[:, :285], keep[:, :285])
        torch.testing.assert_close(keep[:, 285:287].sum(1), before[:, 285:287].sum(1))


if __name__ == "__main__":
    unittest.main()
