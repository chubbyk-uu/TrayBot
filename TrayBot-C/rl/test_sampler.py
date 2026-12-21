"""只在可选的 RL 构建中执行。"""
import json
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

from batch import Batch, Policy, ROOT, native, scenarios
from diagnose import components
from ppo import MirrorActor, PPO, advantages, export, network, relative_reward, reward


class TestSampler(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        (ROOT / "run").mkdir(exist_ok=True)
        cls.cases = [dict(kind="route", seed=0, speed=1.6, mm=15., grade=16., length=6.),
                     dict(kind="flat", seed=2, speed=1.1, yaw=-.2, half=True, drop=1.),
                     dict(kind="step", seed=3, speed=2.9, sharp=True, side="left", mm=145.)]
        cls.zeros = np.zeros(native.parameters, np.float32)
        cls.batch = Batch(cls.cases, cls.zeros, jobs=3)
        cls.batch.validate()

    def test_cli(self):
        with tempfile.TemporaryDirectory(dir=ROOT / "run") as temp:
            out = Path(temp) / "road"
            exe = Path(native.__file__).with_name("traybot")
            subprocess.run([exe, "road", "--headless", "--hardware", "d250", "--controller", "mpc21",
                            "--stabilization", "recovery", "--terrain", "route", "--grade-deg", "16",
                            "--relief-mm", "15", "--length-m", "6", "--target-mps", "1.6", "--out", out],
                           cwd=ROOT, check=True)
            cli = json.loads((out / "metrics.json").read_text())
            for key in ("pass", "counts", "end", "speed_mae", "yaw_mae", "stop_mae", "road",
                        "ball_rms_mm", "ball_peak_mm", "cost", "mpc"):
                self.assertEqual(cli[key], self.batch.metrics[0][key], key)

    def test_native_zero_parallel(self):
        serial = Batch(self.cases)
        self.assertEqual(self.batch.metrics, serial.metrics)
        for k in ("obs", "delta", "cost"):
            np.testing.assert_array_equal(getattr(serial, k), getattr(self.batch, k))

    def test_history_masks_and_costs(self):
        for x, m in zip(self.batch.obs, self.batch.metrics):
            self.assertTrue((x[0, :-36] == 0).all())
            self.assertTrue((x[0, -12:-10] == 0).all())
            np.testing.assert_array_equal(x[1, :-36], x[0, 36:])
            self.assertNotEqual(m["truncated"], m["terminated"])
        self.assertTrue((self.batch.obs[1, :, -12:-10] == 0).all())
        self.assertTrue(self.batch.metrics[1]["truncated"])
        self.assertEqual(self.batch.metrics[1]["counts"]["physics"], 32000)
        self.assertTrue(self.batch.metrics[2]["terminated"])
        self.assertLess(self.batch.metrics[2]["decisions"], native.samples)
        self.assertTrue((reward(self.batch)[~self.batch.mask] == 0).all())
        for row, m in zip(self.batch.cost, self.batch.metrics):
            fields = ("position2", "relative_speed2", "tilt2", "speed_error2", "yaw_error2", "torque2", "slew2")
            totals = [m["cost"][key] for key in fields] + [m["ball_peak_mm"] / 1000]
            np.testing.assert_allclose(row.sum(axis=0, dtype=np.float64), totals, rtol=1e-6)

    def test_actor_replay(self):
        torch.manual_seed(77)
        actor = network(4)
        torch.nn.init.normal_(actor[-1].weight, std=.01)
        w = export(actor)
        cases = [self.cases[2]] * 2
        eps = np.zeros((2, native.samples, 4), np.float32)
        eps[:, 1] = [.1, -.2, .3, -.4]
        b = Batch(cases, w, noise=eps, jobs=2)
        with torch.no_grad():
            prediction = actor(torch.from_numpy(b.obs[b.mask])).numpy()
        np.testing.assert_allclose(b.mean[b.mask], prediction, atol=2e-6)
        np.testing.assert_array_equal(b.obs[0], b.obs[1])
        np.testing.assert_allclose(b.raw[0, 1], b.mean[0, 1] + eps[0, 1], atol=1e-7)
        self.assertTrue((np.abs(b.delta) <= [.800001, .800001, .240001, .240001]).all())
        self.assertFalse(np.array_equal(b.obs[0], self.batch.obs[2]))
        self.assertEqual(b.metrics[0], b.metrics[1])
        self.assertEqual(b.metrics[0], Batch(cases[:1], w, noise=eps[:1]).metrics[0])

    def test_isolation(self):
        # Same initial sensors, different hidden road and future disturbance.
        a = self.cases[2]
        b = dict(a, mm=90., challenge=dict(push_y_Ns=1.))
        r = Batch([a, b], self.zeros, jobs=2)
        np.testing.assert_array_equal(r.obs[0, :200], r.obs[1, :200])

    def test_invalid_input(self):
        with self.assertRaises((RuntimeError, ValueError)):
            Batch(self.cases, record=True)
        with self.assertRaises((RuntimeError, ValueError)):
            Batch(self.cases, self.zeros[:-1])
        with self.assertRaises((RuntimeError, ValueError)):
            Batch(self.cases, self.zeros, noise=np.empty((1, 1, 4), np.float32))
        with self.assertRaises((RuntimeError, ValueError)):
            Batch([dict(self.cases[0], kind="bad")])
        with self.assertRaises((RuntimeError, ValueError)):
            Batch(self.cases, np.full_like(self.zeros, np.nan))

    def test_mirror(self):
        torch.manual_seed(5)
        actor = MirrorActor()
        torch.nn.init.normal_(actor.net[-1].weight, std=.03)
        x = torch.randn(8, native.inputs)
        reflected = actor.reflect(x)
        torch.testing.assert_close(actor.reflect(reflected), x)
        torch.testing.assert_close(actor(reflected), actor(x)[:, [1, 0, 2, 3]] * actor.directions)
        straight = actor(x + reflected)
        torch.testing.assert_close(straight[:, 0], straight[:, 1])
        torch.testing.assert_close(straight[:, 3], torch.zeros_like(straight[:, 3]))
        with tempfile.TemporaryDirectory(dir=ROOT / "run") as folder:
            p = Path(folder) / "actor.npz"
            Policy(export(actor), True).save(p)
            policy = Policy.load(p)
            self.assertTrue(policy.mirror)
            batch = Batch(self.cases[2:], policy, record=True)
            with torch.no_grad():
                expected = actor(torch.from_numpy(batch.obs[batch.mask])).numpy()
            np.testing.assert_allclose(batch.mean[batch.mask], expected, atol=2e-6)
            self.assertEqual(Batch(self.cases[2:], policy).metrics, batch.metrics)
            trace = batch.trace
            self.assertEqual(len(trace["t_us"]), batch.metrics[0]["counts"]["physics"])
            np.testing.assert_array_equal(np.diff(trace["t_us"]), 1000)
            self.assertAlmostEqual(np.hypot(trace["ball_x"], trace["ball_y"]).max() * 1000,
                                   batch.metrics[0]["ball_peak_mm"])

    def test_diagnostic_components(self):
        # Split the output before tanh. Closed-loop trajectories cannot be
        # added together, so check the projection on the same observation.
        weights = np.random.default_rng(31).normal(0., .05, native.parameters).astype(np.float32)
        parts = dict(components(Policy(weights.copy(), mirror=True, rate_weighted=True)))
        np.testing.assert_array_equal(parts["full"].weights, weights)
        self.assertIsNone(parts["baseline"])
        actor = MirrorActor()
        x = torch.linspace(-1., 1., native.inputs).unsqueeze(0)
        actions = {}
        for name, policy in parts.items():
            if policy is None:
                continue
            self.assertTrue(policy.mirror and policy.rate_weighted)
            torch.nn.utils.vector_to_parameters(torch.from_numpy(policy.weights), actor.parameters())
            actions[name] = actor(x)[0].detach().numpy()
        np.testing.assert_array_equal(actions["wheels"][2:], 0.)
        np.testing.assert_array_equal(actions["gimbal"][:2], 0.)
        np.testing.assert_allclose(actions["wheels"] + actions["gimbal"], actions["full"], atol=2e-7)
        common, diff = actions["common"], actions["differential"]
        self.assertGreater(abs(diff[0]), 1e-5)
        self.assertAlmostEqual(common[0], common[1])
        self.assertAlmostEqual(diff[0], -diff[1])
        np.testing.assert_allclose(common + diff, actions["wheels"], atol=2e-7)

    def test_feedback(self):
        actor = MirrorActor()
        actor.feedback(velocity=1.)
        # Straight motion with zero error cannot command a steady steering trim.
        x = torch.zeros(3, native.inputs)
        frame = x[:, -native.width:]
        frame[:, [3, 7, 8, 34]] = .9
        frame[:, [24, 25]] = 1.
        frame[1, 21] = frame[2, 22] = .5
        with torch.no_grad():
            mu = actor(x)
            torch.testing.assert_close(mu[0], torch.zeros(4))
            self.assertLess(mu[1, 2], 0.)
            self.assertGreater(mu[2, 3], 0.)
            arm = 5. / 7 * .09 + .025
            frame[1, 31] = -.2 / (3. * arm)
            frame[2, 30] = .2 / (3. * arm)
            torch.testing.assert_close(actor(x), torch.zeros(3, 4), atol=1e-6, rtol=0.)

    def test_wheel_attenuation(self):
        # Constant nonzero requests let us recover the instantaneous gain
        # before smoothing. The original motion reference must stay unchanged.
        weights = self.zeros.copy()
        weights[-4:] = [.2, .2, .1, 0.]
        with tempfile.TemporaryDirectory(dir=ROOT / "run") as folder:
            path = Path(folder) / "policy.npz"
            Policy(weights, mirror=True, rate_weighted=True).save(path)
            policy = Policy.load(path)
            self.assertTrue(policy.rate_weighted)
            batch = Batch(self.cases[2:], policy)
        mask = batch.mask[0] & self.batch.mask[2]
        np.testing.assert_array_equal(batch.obs[0, mask, -2:], self.batch.obs[2, mask, -2:])
        delta = batch.delta[0, mask]
        target = (delta[1:] - .65 * delta[:-1]) / .35
        self.assertLess(target[:, 0].min(), .5 * .8 * np.tanh(.2))
        self.assertGreater(target[:, 0].max(), .99 * .8 * np.tanh(.2))
        np.testing.assert_allclose(target[:, 2], .24 * np.tanh(.1), atol=1e-7)

    def test_independent_streams(self):
        train = scenarios("train", 9, 12)
        self.assertEqual(train[6:], scenarios("train", 9, 6, start=6))
        seeds = {s["seed"] for split in ("train", "dev", "test") for s in scenarios(split, 9, 12)}
        self.assertEqual(len(seeds), 36)

    def test_returns_stop_at_failure(self):
        valid = np.array([[True, True, False], [True, True, True]])
        r = np.array([[1., -8., 99.], [1., 2., 3.]])
        adv, ret = advantages(r, np.ones_like(r), valid, gamma=1, lam=1)
        np.testing.assert_array_equal(ret, [[-7., -8., 0.], [6., 5., 3.]])
        np.testing.assert_array_equal(adv[~valid], [0.])

    def test_ppo_step(self):
        torch.manual_seed(99)
        agent = PPO("cpu")
        initial = export(agent.actor)
        np.testing.assert_array_equal(agent.actor(torch.ones(1, native.inputs)).detach().numpy(), 0.)
        eps = np.random.default_rng(21).normal(0, .12, (1, native.samples, 4)).astype(np.float32)
        batch = Batch(self.cases[2:], initial, noise=eps)
        batch.validate()
        stats = agent.update(batch, .12)
        self.assertEqual(stats["steps"], batch.metrics[0]["decisions"])
        self.assertTrue(np.isfinite(stats["kl"]))
        self.assertFalse(np.array_equal(export(agent.actor), initial))

    def test_paired_return_keeps_reference_tail(self):
        mask = np.array([[True, False, False], [True, True, True]])
        raw = np.array([[-8., 0., 0.], [1., 2., 3.]])
        base = np.array([[1., 2., 3.], [-8., 0., 0.]])
        difference = relative_reward(raw, base, mask, gamma=.5)
        np.testing.assert_allclose(difference @ [1., .5, .25],
                                   (raw - base) @ [1., .5, .25])
        np.testing.assert_array_equal(difference[~mask], [0., 0.])


if __name__ == "__main__":
    unittest.main()
