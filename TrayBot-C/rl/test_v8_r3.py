"""Unit tests for V8-2R3 Step 1A/1B multi-step Retrace, near-policy soft n-step, and seed isolation."""

import unittest

import numpy as np
import torch
import v8_r3 as r3
import v8_sac as sac
import v8r


class TestV8R3(unittest.TestCase):
    def test_retrace_3_matches_v8r_exactly(self):
        torch.manual_seed(0)
        B = 16
        one = torch.randn(3, B)
        actual = torch.randn(2, B)
        ratio_log = torch.randn(2, B)
        valid = torch.randint(0, 2, (2, B)).bool()

        ref_ret, ref_c1, ref_w = v8r.retrace(one, actual, ratio_log, valid)
        new_ret, eff = r3.retrace_n(one, actual, ratio_log, valid, v8r.LAMBDA)
        torch.testing.assert_close(new_ret, ref_ret, atol=1e-6, rtol=1e-6)
        torch.testing.assert_close(eff.mean(), 1.0 + ref_c1 + ref_w, atol=1e-6, rtol=1e-6)

    def test_retrace_n_truncates_at_broken_link_and_computes_eff_len(self):
        H, B = 16, 4
        one = torch.ones(H, B)
        actual = torch.zeros(H - 1, B)
        ratio_log = torch.zeros(H - 1, B)  # on-policy -> exp(0) = 1
        valid = torch.ones(H - 1, B, dtype=torch.bool)
        valid[4, 1] = False  # break link between step 4 and 5 for column 1
        valid[0, 2] = False  # break immediately for column 2

        lam = 0.97
        ret, eff = r3.retrace_n(one, actual, ratio_log, valid, lam)
        # Unbroken col 0: eff = sum_{k=0}^{15} lam^k
        expected_full = sum(lam**k for k in range(H))
        expected_col1 = sum(lam**k for k in range(5))
        self.assertAlmostEqual(eff[0].item(), expected_full, places=5)
        self.assertAlmostEqual(eff[1].item(), expected_col1, places=5)
        self.assertAlmostEqual(eff[2].item(), 1.0, places=5)
        # ret col 2 must equal one[0, 2]
        self.assertAlmostEqual(ret[2].item(), 1.0, places=6)

    def test_nstep_soft_n_matches_manual_rollout(self):
        H, B = 6, 3
        rewards = torch.tensor(
            [[1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [1.0, 2.0, 3.0], [1.0, 2.0, 3.0]]
        )
        ends = torch.zeros(H, B)
        ent = torch.full((H - 1, B), 0.1)
        boot = torch.full((H, B), 10.0)
        valid = torch.ones(H - 1, B, dtype=torch.bool)
        valid[2, 1] = False  # col 1 stops at index 2 (3 valid steps: 0,1,2)
        valid[0, 2] = False  # col 2 stops at index 0 (1 valid step: 0)

        ret, eff = r3.nstep_soft_n(rewards, ends, ent, boot, valid)
        g = sac.GAMMA
        # Manual col 0 (all 6 steps valid, last_idx=5)
        m0 = sum((g**t) * 1.0 for t in range(6)) - sum((g**t) * 0.1 for t in range(1, 6)) + (g**5) * 10.0
        # Manual col 1 (last_idx=2)
        m1 = sum((g**t) * 2.0 for t in range(3)) - sum((g**t) * 0.1 for t in range(1, 3)) + (g**2) * 10.0
        # Manual col 2 (last_idx=0)
        m2 = 3.0 + 10.0
        self.assertAlmostEqual(ret[0].item(), m0, places=5)
        self.assertAlmostEqual(ret[1].item(), m1, places=5)
        self.assertAlmostEqual(ret[2].item(), m2, places=5)
        self.assertEqual(eff.tolist(), [6.0, 3.0, 1.0])

    def test_seed_disjointness_and_plan_structure(self):
        train_specs = [s for b in range(r3.BANKS) for s in r3.plan_r3(b, r3.SEED_TRAIN)]
        val_specs = [s for b in range(10) for s in r3.plan_r3(b, r3.SEED_VAL)]
        pt_specs = [s for b in range(12) for s in r3.plan_r3(b, r3.SEED_PAIR_TRAIN)]
        s_tr = {s["seed"] for s in train_specs}
        s_va = {s["seed"] for s in val_specs}
        s_pt = {s["seed"] for s in pt_specs}
        self.assertFalse(s_tr & s_va)
        self.assertFalse(s_tr & s_pt)
        self.assertFalse(s_va & s_pt)
        # Check slope_stop count and push coverage per bank
        bank0 = r3.plan_r3(0, r3.SEED_TRAIN)
        self.assertEqual(sum(s["task"] == "slope_stop" for s in bank0), 24)
        self.assertEqual(sum(s["task"] == "slope_stop" and s["kind"] == "uphill" for s in bank0), 18)
        self.assertEqual(sum("push" in s and s["task"] == "slope_stop" for s in bank0), 4)

    def test_native_sampler_and_compute_backup_smoke(self):
        import v8_stop as stop_mod
        from v76pure_sample import Sampler

        net = stop_mod.FineTune(device="cpu")
        net.start(8050)
        specs = r3.plan_r3(0, r3.SEED_TRAIN)[:8]
        pool = Sampler(specs)
        eps = np.zeros((8, 64, 4), dtype="f")
        rows, extra = sac.sample(pool, net.actor.native(), eps, stop_mod.B)
        packed = stop_mod.pack(rows, extra, 1)
        bkt = r3.classify_buckets(specs, rows, extra)
        self.assertEqual(len(bkt), len(packed))
        replay = r3.MultiStepReplay(packed, device="cpu")
        rows_seq = replay.draw(16, 8)
        y_ret, eff_ret = r3.compute_backup(net, rows_seq, torch.zeros(8, 16, 2), 8, 0.97, mode="retrace")
        y_ns, eff_ns = r3.compute_backup(net, rows_seq, torch.zeros(8, 16, 2), 8, 1.0, mode="nstep")
        self.assertTrue(torch.isfinite(y_ret).all() and torch.isfinite(y_ns).all())
        self.assertTrue((eff_ret >= 1.0).all() and (eff_ns >= 1.0).all())


if __name__ == "__main__":
    unittest.main()
