import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch
from v7 import init
from v8_grade import setup
from v8_stop import (
    OBS,
    B,
    FineTune,
    pack,
    parent,
    restore,
    reward_bonus,
    sac,
    snapshot,
    v8r,
)
from v76pure_sample import Sampler, inputs, metrics


def data(net, noisy=False):
    specs = [
        setup(830, "fixed_mass", seed=2001, speed=0.0, seconds=1.0),
        setup(
            930,
            "linear_density",
            "uphill",
            grade=11,
            start=7.8,
            length=3.6,
            speed=1.2,
            seconds=40,
            seed=2002,
        ),
    ]
    pool = Sampler(specs)
    rng = np.random.default_rng(34)
    out = []
    for _ in range(2):
        noise = rng.standard_normal((2, 500, 4), dtype="f") * float(noisy)
        out.append(sac.sample(pool, net.actor.native(), noise, B))
    return tuple(np.concatenate(pair, axis=1) for pair in zip(*out))


class StopTest(unittest.TestCase):
    def setUp(self):
        init(12)
        self.net = FineTune(device="cpu")
        self.net.start(8050)

    def test_equivalence(self):
        n = self.net
        rows, extra = data(n)
        w = parent(8050)
        specs = [
            setup(830, "fixed_mass", seed=2001, speed=0.0, seconds=1.0),
            setup(
                930,
                "linear_density",
                "uphill",
                grade=11,
                start=7.8,
                length=3.6,
                speed=1.2,
                seconds=40,
                seed=2002,
            ),
        ]
        ref = Sampler(specs).collect(w, count=1000)
        np.testing.assert_array_equal(rows, ref)
        self.assertTrue(np.any(extra[1, 700:, 4:7]))
        self.assertFalse(extra[1, 150:600, 4:7].any())
        self.assertFalse(extra[0, ::50, 4:7].any())
        self.assertTrue(np.any(extra[0, 49::50, 7:10]))

    def test_free_transfer(self):
        from v8_baseline import tray_weights
        from v76tray_eval import cases, simulate

        c = next(c for c in cases() if c[0].startswith("M3/"))
        deck = tray_weights()[-1]
        for h in (True, False):
            _, ref = simulate(parent(8050), deck, h, c)
            _, trace = simulate(self.net.actor.export(), deck, h, c)
            np.testing.assert_array_equal(trace, ref)
        w = self.net.actor.export()
        w[-1] = 0
        with self.assertRaisesRegex(RuntimeError, "stop-memory"):
            simulate(w, deck, False, c)

    def test_safety(self):
        from v8_stop_tune import plateau, unsafe

        ok = dict(uphill_alerts=0, downhill_alerts=0, uphill_complete=20, downhill_complete=20)
        self.assertFalse(unsafe(ok))
        self.assertTrue(unsafe(dict(ok, uphill_alerts=1)))
        self.assertTrue(unsafe(dict(ok, downhill_complete=19)))
        panels = [dict(batch=i * 250, park=18, eligible=False) for i in range(1, 4)]
        self.assertFalse(plateau(panels[:2]))
        self.assertTrue(plateau(panels))

    def test_actions_and_privacy(self):
        n = self.net
        with torch.no_grad():
            n.actor.net[0].extra.weight.normal_(std=0.003)
            n.actor.spread.weight.normal_(std=0.06)
        rows, extra = data(n, True)
        z = pack(rows, extra, 1)
        x = torch.tensor(z[:, :OBS])
        g = torch.tensor(z[:, sac.R + 2])
        mu, ls = n.actor.parameters_at(x, g, n.b)
        mirror, ml = n.actor.parameters_at(x[:, n.actor.perm] * n.actor.sign, g, n.b)
        torch.testing.assert_close(mu * n.actor.parity, mirror)
        torch.testing.assert_close(ml, ls)
        np.testing.assert_allclose(
            mu.detach(), inputs(rows)["mean"][..., :2].reshape(-1, 2), atol=2e-5
        )
        np.testing.assert_allclose(ls.exp().detach(), extra[..., 2:4].reshape(-1, 2), atol=2e-6)
        live = z[:-1, sac.R + 1] == 0
        live[999] = False
        np.testing.assert_array_equal(z[:-1, sac.STATE : sac.A][live], z[1:, : sac.STATE][live])
        inputs(rows)["state"][..., sac.OBS :] = 500
        np.testing.assert_array_equal(pack(rows, extra, 1)[:, :OBS], x)

    def test_rewards(self):
        m = {
            k: np.zeros(5)
            for k in (
                "raw_v",
                "raw_w",
                "mid_raw_v",
                "mid_raw_w",
                "ref_v",
                "ref_w",
                "mid_ref_v",
                "mid_ref_w",
                "ev",
                "slew",
            )
        }
        m["dt"] = np.full(5, 0.02)
        m["raw_v"][4] = 1.0
        m["ev"][1], m["slew"][2] = 0.03, 0.3
        x = np.zeros((5, 3))
        x[3, 0] = 0.8
        r = reward_bonus(m, x)
        self.assertTrue((r[1:] < r[0]).all())
        self.assertEqual(r[-1], 0.0)

    def test_trajectory(self):
        rows, extra = data(self.net)
        m = metrics(rows)
        r = reward_bonus(m, extra[..., 4:7])
        self.assertFalse(r[1, 150:600].any())
        good = r[0].mean()
        sliding = r[1, 800:].mean()
        self.assertGreater(good, sliding)
        self.assertGreater(sliding, 0.0)
        print("fixed traces, mean bonus hold / slope", good, sliding)

    @unittest.skipUnless(torch.cuda.is_available(), "CUDA")
    def test_gpu_resume(self):
        self.resume("cuda")

    def test_full_resume(self):
        self.resume("cpu")

    def resume(self, device):
        n = FineTune(device=device)
        n.start(8050)
        rng = np.random.default_rng(1)
        replay = v8r.Replay(2048, device=device)
        z = pack(*data(n, True), 1)
        replay.add(z)
        replay.add(z)
        n.update(replay, 49, 4, 64)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / "resume.pt"
            snapshot(path, n, replay, n.actor.export(), rng, "train", 50)
            ref = n.update(replay, 51, 4, 64)
            other = FineTune(device=device)
            restored, ema, meta = restore(path, other, rng)
            snapshot(path, other, restored, ema, rng, **meta)
            self.assertEqual(restored.cursor, replay.cursor)
            self.assertEqual(ref, other.update(restored, 51, 4, 64))
            np.testing.assert_array_equal(n.actor.export(), other.actor.export())
            np.testing.assert_array_equal(ema[: len(parent(8050))], parent(8050))


if __name__ == "__main__":
    unittest.main()
