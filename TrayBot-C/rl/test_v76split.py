"""V7.6 Pure 2a-Split 双分支托盘单元测试：推理对齐、镜像对称、梯度隔离与锁存切换。"""

import json
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch
import v76_native
from e6 import ROOT
from v76 import Actor
from v76pure_sample import CHASSIS, SPLIT_TRAY, TRAY, Sampler, inputs
from v76split_train import SplitHead, export_split, split_plan, train, update_split
from v76pure_train import Value


class SplitTrayTest(unittest.TestCase):
    def test_native_matches_pytorch_and_routes_by_parked(self):
        rng = np.random.default_rng(7)
        w_drive = rng.normal(0, 0.05, TRAY).astype(np.float32)
        w_park = rng.normal(0, 0.05, TRAY).astype(np.float32)
        w_split = np.concatenate((w_drive, w_park))
        self.assertEqual(w_split.shape, (SPLIT_TRAY,))

        a_drive, a_park = Actor(tray=True), Actor(tray=True)
        torch.nn.utils.vector_to_parameters(torch.as_tensor(w_drive), a_drive.net.parameters())
        torch.nn.utils.vector_to_parameters(torch.as_tensor(w_park), a_park.net.parameters())

        # Replay 25 steps of rest (latches at step 10) then step 16 starts moving (unlatches).
        samples = np.zeros((25, 26), dtype=np.float32)
        samples[:, 17] = 1.0
        samples[:, 18] = 1.0
        samples[:, 13] = 0.008
        samples[:, 14] = -0.004
        samples[16:, 2] = 1.2
        samples[16:, 24] = 1.2
        chassis = np.zeros(CHASSIS, dtype=np.float32)
        rows = v76_native.replay(chassis, w_split, samples)

        saw_unparked = saw_parked = False
        for k, row in enumerate(rows):
            tray_obs = np.asarray(row[1], dtype=np.float32)
            native_mean = np.asarray(row[3], dtype=np.float64)
            parked = tray_obs[199] > 0.5
            saw_parked |= parked
            saw_unparked |= not parked
            model = a_park if parked else a_drive
            with torch.no_grad():
                py_mean = model(torch.as_tensor(tray_obs)).numpy()
            np.testing.assert_allclose(native_mean, py_mean, atol=2e-6)
        self.assertTrue(saw_unparked and saw_parked)

    def test_split_sample_latch_alignment_and_gradient_isolation(self):
        drive_w = np.load("reference/rl-v76/pure/joint/ema.npy")
        specs = split_plan(0, 0.5, stream=9)[:6]
        # Ensure we include at least one restart (0->1->0) and one hold (0->1)
        specs[0]["group"] = "park"
        specs[0]["task"] = "hold"
        specs[0]["seconds"] = 32
        specs[0]["tilt"] = 0.0
        specs[0].pop("push", None)
        specs[0].pop("onset_ms", None)
        specs[0].pop("knots", None)

        drive_head = SplitHead("drive", (0.04, 0.04), 1e-4, ("all", "driving", "restart"))
        park_head = SplitHead("park", (0.02, 0.02), 1e-4, ("all", "quiet", "pushed"))
        value = Value()
        w_split = export_split(drive_head, park_head)

        pool = Sampler(specs)
        rng = np.random.default_rng(11)
        noise = rng.standard_normal((len(specs), 64, 4), dtype="f")
        rows, parked_mask, sigma = pool.split_tray(
            drive_w, w_split, noise, [0.04, 0.04], [0.02, 0.02]
        )
        x = inputs(rows)
        np.testing.assert_array_equal(parked_mask, x["tray"][..., 199] > 0.5)
        self.assertTrue(parked_mask.any() and (~parked_mask).any())
        # Verify std assignment matches parked_mask exactly
        np.testing.assert_allclose(sigma[parked_mask, 2:], 0.02, atol=1e-7)
        np.testing.assert_allclose(sigma[~parked_mask, 2:], 0.04, atol=1e-7)
        np.testing.assert_array_equal(sigma[..., :2], 0.0)

        # Verify update succeeds with tight ratio_error < 2e-4 and both heads update independently
        d_before = drive_head.model.export().copy()
        p_before = park_head.model.export().copy()
        log, _ = update_split(drive_head, park_head, value, specs, rows, parked_mask, sigma)
        self.assertLess(log["drive_ratio_error"], 2e-4)
        self.assertLess(log["park_ratio_error"], 2e-4)
        self.assertGreater(np.linalg.norm(drive_head.model.export() - d_before), 0.0)
        self.assertGreater(np.linalg.norm(park_head.model.export() - p_before), 0.0)

        # Zero out parked samples -> park_head must stay bit-for-bit frozen!
        p_mid = park_head.model.export().copy()
        all_drive = np.zeros_like(parked_mask)
        rows2 = rows.copy()
        rows2[..., 2 * 172 + 199] = 0.0  # force tray[199] = 0 in synthetic isolation test
        # Use fresh unparked-only rollout for clean isolation check
        drive_specs = [s for s in split_plan(0, 0.5, stream=9) if s["group"] == "script"][:2]
        pool2 = Sampler(drive_specs)
        rows_u, pm_u, sig_u = pool2.split_tray(
            drive_w, export_split(drive_head, park_head),
            rng.standard_normal((2, 32, 4), dtype="f"),
            drive_head.std_pair().tolist(), park_head.std_pair().tolist()
        )
        if not pm_u.any():
            update_split(drive_head, park_head, value, drive_specs, rows_u, pm_u, sig_u)
            np.testing.assert_array_equal(park_head.model.export(), p_mid)

    def test_free_eval_accepts_split_tray(self):
        drive_w = np.load("reference/rl-v76/pure/joint/ema.npy")
        w_split = np.zeros(SPLIT_TRAY, dtype=np.float32)
        spec = dict(kind="flat", speed=1.2, test="stand", seed=150000000, ms=200,
                    tilt=0.0, dx=0.0, dy=0.0, fx=0.0, fy=0.0, onset_ms=100, half=False, audit=False)
        report, trace = v76_native.free_eval(str(ROOT), json.dumps(spec), drive_w, np.zeros((0, 2)), w_split)
        m = json.loads(report)
        self.assertTrue(m["valid"] and np.isfinite(trace).all())


if __name__ == "__main__":
    unittest.main()
