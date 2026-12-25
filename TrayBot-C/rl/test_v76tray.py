"""验证自由球采样、原生打分与驾驶输入的时序。"""
import json
import unittest

import numpy as np
import v76_native

from test_v76pure import plane
from v76pure_sample import TRAY, Sampler, inputs, metrics
from v76pure_train import schedule
from v76tray import FROZEN, frozen_chassis


class TrayTest(unittest.TestCase):
    def test_adaptive_tray(self):
        import torch
        from v76 import Actor
        from v76pure_sample import exploration_std, TRAY_PARK_FLOOR
        w = frozen_chassis()
        tray = np.load("reference/rl-v76/pure/tray-flat/ema.npy")
        specs = [plane(fixed=False, knots=[[0, 0, 0], [610, 0, .3], [1000, 1., 0]])]
        z = np.random.default_rng(177).standard_normal((1, 240, 4), dtype="f")
        base = [.024, .035]
        rows, factors, sigma = Sampler(specs).adaptive_tray(w, tray, z, base)
        m = metrics(rows)
        np.testing.assert_array_equal(rows, Sampler(specs).collect(w, tray, noise=z*sigma))
        np.testing.assert_array_equal(sigma[..., :2], 0)
        np.testing.assert_array_equal(factors[..., 2], factors[..., 3])
        f = factors[0, :, 2]
        self.assertAlmostEqual(f[30], .2)
        self.assertEqual(f[31], 1.)
        self.assertEqual(f[200], 1.)
        self.assertEqual(m["episode"][0, 200], 1)
        np.testing.assert_array_equal(f[(m["raw_v"][0] != 0) | (m["raw_w"][0] != 0)], 1.)
        np.testing.assert_allclose(sigma[0, 30, 2:], [.005, .007])
        z[:, 30:] *= -1
        _, other, _ = Sampler(specs).adaptive_tray(w, tray, z, base)
        np.testing.assert_array_equal(factors[:, :31], other[:, :31])
        actor = Actor(True)
        scale = torch.tensor(factors[..., 2:])
        for s in (base, [.003, .026]):
            with torch.no_grad():
                actor.log_std.copy_(torch.tensor(s).log())
            std = exploration_std(actor, scale, wheels=False, tray_park_floor=TRAY_PARK_FLOOR)
            expected = np.minimum(s, np.maximum(.005, np.array(s)*scale.numpy()))
            np.testing.assert_allclose(std.detach().numpy(), expected, rtol=1e-6)
        std[0, 30].sum().backward()
        torch.testing.assert_close(actor.log_std.grad, torch.tensor([.003, .0052]))

    def test_recovery_exploration(self):
        w = frozen_chassis()
        tray = np.load("reference/rl-v76/pure/tray-flat/ema.npy")
        for half in (False, True):
            specs = [plane(fixed=False, half=half, push=[k, 0], onset_ms=1000) for k in (1., -1.)]
            rows, f, _ = Sampler(specs).adaptive_tray(w, tray, np.zeros((2, 200, 4), "f"), [.04, .04])
            self.assertTrue(metrics(rows)["parked"][:, 50:52].all())
            np.testing.assert_allclose(f[:, 50, 2:], .2)
            np.testing.assert_array_equal(f[:, 51, 2:], 1.)
            np.testing.assert_allclose(f[:, -1, 2:], .2)
            self.assertTrue(np.any((f[..., 2] > .2) & (f[..., 2] < 1)))

    def test_weights_and_schedule(self):
        with self.assertRaises(ValueError):
            frozen_chassis(FROZEN.with_name("raw.npy"))
        self.assertEqual(schedule("2a", 750), (14, 14 / 15, True))
        self.assertEqual(schedule("2a", 751), (15, 1., False))

    def test_free(self):
        w = frozen_chassis()
        tray = np.random.default_rng(4).normal(0, .01, TRAY).astype("f")
        for half in (False, True):
            for manual in (True, False):
                spec = plane(fixed=False, half=half, speed=0. if manual else 1.2)
                cmd = np.zeros((0, 2))
                if manual:
                    spec["knots"] = [[0, 0, 0], [310, .92, -.4], [730, -.3, .22], [1000, 0, 0]]
                    cmd = np.zeros((400, 2))
                    for t, v, yaw in spec["knots"]:
                        cmd[t // 10:] = v, yaw
                eval_spec = dict(spec, speed=1.2, ms=4000, test="M3")
                report, x = v76_native.free_eval(".", json.dumps(eval_spec), w, cmd, tray)
                rows = Sampler([spec]).collect(w, tray, count=200)[0]
                m, a = metrics(rows), inputs(rows)
                n = len(x) // 20
                self.assertGreater(n, 15)
                self.assertEqual(int(np.flatnonzero(m["end"])[0]), (len(x) - 1) // 20)
                self.assertTrue(json.loads(report)["valid"])
                x = x[:n * 20]
                for fields, expected in (
                    (("v", "yaw"), x[19::20, 6:8]),
                    (("ref_v", "ref_w"), x[::20, 8:10]),
                    (("mid_ref_v", "mid_ref_w"), x[10::20, 8:10]),
                    (("heading", "parked"), x[::20, 24:26]),
                ):
                    np.testing.assert_array_equal(np.stack([m[k][:n] for k in fields], 1), expected.astype("f"))
                if manual:
                    for key, target in (("raw_v", cmd[::2, 0]), ("mid_raw_w", cmd[1::2, 1])):
                        np.testing.assert_array_equal(m[key][:n], target[:n].astype("f"))
                np.testing.assert_array_equal(a["mean"], a["action"])
                np.testing.assert_array_equal(a["tray"][:, 27:29], a["wheel"])
                np.testing.assert_array_equal(a["target"][:n, 2:], x[::20, 22:24].astype("f"))
                radius = np.linalg.norm(x[:, 2:4], axis=1).reshape(-1, 20)
                np.testing.assert_allclose(m["ball_rms"][:n], np.sqrt((radius**2).mean(1)), atol=1e-8)

    def test_flat_gate_and_strict_fast_limit(self):
        from v76tray_eval import cases, summarize
        scores = []
        for name, spec, _ in cases():
            group = name.split("/")[0]
            if group in ("M3", "brake", "slalom") or name == "park/830-fixed_mass":
                scores.append(dict(arm="ema", half=False, group=group, id=name, end="time",
                                   target=spec["speed"], net_mm=0, pitch=0, roll=0,
                                   speed=.01, yaw=.01, passed=True))
        self.assertTrue(summarize(scores, True)["proceed"])
        next(r for r in scores if r["group"] == "M3" and r["target"] == 3)["speed"] = .1
        self.assertFalse(summarize(scores, True)["proceed"])

    def test_common_window(self):
        from v76tray_pairs import window
        for k in (1, 2):
            x = np.zeros((16000*k, 3))
            x[4500*k-1:5800*k-1, 0] = 1.
            x[7000*k-1:8500*k-1, 1] = .6
            spec = dict(speed=1., yaw=.6)
            measures = window(x, spec, k)
            self.assertEqual(measures["speed"], 0.)
            self.assertEqual(measures["yaw"], 0.)
            self.assertIsNone(window(x[:4200*k], spec, k)["speed"])
            self.assertIsNone(window(x[:8000*k], spec, k)["stop"])

    def test_fixed_cohort_is_independent_of_new_scores(self):
        from v76pure_report import read
        from v76tray_park import BASE, pair, summarize
        a = read(BASE/"scores.tsv.gz")
        b = [r.copy() for r in a]
        reference = read(BASE/"pairs.tsv.gz")
        case = next(r for r in reference if r["shared"] == "True" and r["half"] == "False")
        change = next(r for r in b if r["arm"] == "ema" and r["half"] == "False"
                      and r["id"] == "road/" + case["id"])
        change["passed"] = "False"
        rows = pair(a, b, reference)
        self.assertEqual(sum(r["delta"] for r in rows), -1)
        groups = {s["group"]: s for s in summarize(rows)
                  if s["half"] == "False" and s["arm"] == "test"}
        self.assertEqual(groups["fixed30"]["n"], 30)
        self.assertEqual(groups["fixed30"]["passed"], 29)
        self.assertAlmostEqual(groups["fixed30"]["rms"], 9.20167971, places=6)
        self.assertEqual(groups["shared_road"]["n"], 30)
        change["seed"] = "-1"
        with self.assertRaises(AssertionError):
            pair(a, b, reference)

    def test_park_gate_requires_all_configurations(self):
        from v76tray_park import gates
        scores = [dict(arm="ema", half=h, motion="69", park="18", stand="24", restart="6",
                       standard="20", push="2", fast="True", pitch=".175", proceed="True")
                  for h in ("False", "True")]
        self.assertTrue(all(r["passed"] for r in gates(scores)))
        scores[0]["park"] = "15"
        scores[1]["pitch"] = ".20"
        self.assertFalse(any(r["passed"] for r in gates(scores)))

    def test_ball_is_free_and_hidden_from_drive(self):
        w = frozen_chassis()
        tray = np.zeros(TRAY, "f")
        specs = [plane(fixed=False, offset=[off, .0]) for off in (.0, .02)]
        rows = Sampler(specs).collect(w, tray, count=1)
        x, m = inputs(rows), metrics(rows)
        np.testing.assert_array_equal(x["chassis"][0], x["chassis"][1])
        np.testing.assert_array_equal(x["mean"][0], x["mean"][1])
        self.assertGreater(m["ball"][1, 0] - m["ball"][0, 0], .018)


if __name__ == "__main__":
    unittest.main()
