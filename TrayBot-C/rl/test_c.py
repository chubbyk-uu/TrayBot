"""原生执行器、观测镜像、训练专用输入和闭环回放的回归测试。"""
import json
import math
import os
import subprocess
import tempfile
from pathlib import Path
import unittest

import numpy as np
from scipy.spatial.transform import Rotation
import torch

from batch import Batch
from batch_c import CAPS, CHANNELS, INPUTS, PRIV, ROOT, SIZE, PolicyC, Sample, curriculum, native, scenarios
from ppo_c import Agent, SymmetricMLP, export, log_prob, reward


class TestC(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.set_num_threads(1)
        (ROOT/"run").mkdir(exist_ok=True)
        cls.zero = PolicyC(np.zeros(SIZE, "f"))
        cls.step = scenarios("test", 910732, 1, start=237)[0]

    def test_bank(self):
        for yaw in [-2., 0., 2.5]:
            q = Rotation.from_euler("ZYX", [yaw, .22, -.13]).as_quat(scalar_first=True)
            for sign in (1, -1):
                self.assertAlmostEqual(native.c_roll(sign*q), -.13)

    def test_course_maneuvers(self):
        flat = dict(kind="flat", seed=0, speed=1.2)
        braking = dict(flat, maneuver="brake")
        batch = Sample([flat, braking, dict(flat, yaw=.6), dict(flat, yaw=.6, maneuver="slalom")])
        batch.validate()
        regular, brake, turn, slalom = batch.metrics
        with tempfile.TemporaryDirectory(dir=ROOT/"run") as temp:
            out = Path(temp)/"brake"
            subprocess.run([Path(native.__file__).with_name("traybot"), "road", "--headless",
                            "--controller", "mpc21", "--stabilization", "recovery",
                            "--terrain", "flat", "--target-mps", "1.2", "--maneuver", "brake",
                            "--yaw-radps", "0", "--out", out], cwd=ROOT, check=True)
            cli = json.loads((out/"metrics.json").read_text())
        for metrics in (brake, Batch([braking]).metrics[0]):
            for key in ("speed_mae", "ball_rms_mm", "road", "cost"):
                self.assertEqual(metrics[key], cli[key], key)
        self.assertNotEqual(regular["road"]["brake_distance_m"], brake["road"]["brake_distance_m"])
        self.assertNotEqual(turn["road"]["reverse_yaw_mae"], slalom["road"]["reverse_yaw_mae"])
        self.assertGreaterEqual(batch.obs[2, :, -CHANNELS+35].min(), 0.)
        self.assertLess(batch.obs[3, :, -CHANNELS+35].min(), 0.)
        with self.assertRaisesRegex(RuntimeError, "unknown maneuver"):
            Sample([dict(flat, maneuver="unknown")])

    def test_identity(self):
        for case in (self.step, dict(kind="route", speed=1.2, length=6., grade=16., mm=20.,
                                     seed=0, lag_ms=2., half=True)):
            ref = Batch([case])
            base = Sample([case], record=True)
            new = Sample([case], self.zero, record=True)
            for key, value in ref.metrics[0].items():
                if key != "decisions":
                    self.assertEqual(new.metrics[0][key], value, key)
            self.assertEqual(new.metrics, base.metrics)
            self.assertEqual(new.trace.tobytes(), base.trace.tobytes())
            np.testing.assert_array_equal(new.delivered2, 0.)
            np.testing.assert_array_equal(np.diff(new.trace[:, 0]), 500 if case.get("half") else 1000)
            self.assertEqual(len(new.trace), 32000 if case.get("half") else 16000)
            x = new.obs[0, :, -CHANNELS:]
            stride = 20 if case.get("half") else 10
            req = new.trace[::stride, 1:5]
            np.testing.assert_allclose(x[:, 36:40], np.clip(req/[8,8,4,4], -4,4), atol=1e-6)
            self.assertGreater(np.max(abs(x[:, 40:42])), 0.)

    def test_forward_reuse(self):
        policy = PolicyC.load(ROOT/"reference/rl-v3c2/B-0250.npz")
        for spec in (dict(kind="flat", yaw=.45, challenge=dict(push_y_Ns=1.)),
                     dict(kind="groove", mm=30., sharp=True, side="right", half=True),
                     dict(kind="route", length=6., mm=15., grade=12., lag_ms=2., drop=.05)):
            case = dict(spec, speed=1.2, seed=123)
            original = Sample([case], policy, record=True)
            fast = Sample([case], policy, record=True, reuse_forward=True)
            fast.validate()
            self.assertEqual(original.metrics, fast.metrics)
            self.assertEqual(original.trace.tobytes(), fast.trace.tobytes())
            self.assertEqual(original._data.tobytes(), fast._data.tobytes())

    def test_finite_before_step(self):
        agent = Agent("cpu")
        b = Sample([dict(kind="flat", speed=1.2, seed=123)], self.zero, short=True)
        b.raw[:] = np.nan
        initial = export(agent.actor)
        with self.assertRaisesRegex(RuntimeError, "non-finite PPO gradient"):
            agent.update(b, CAPS)
        self.assertEqual(len(agent.optim.state), 0)
        np.testing.assert_array_equal(initial, export(agent.actor))

    @unittest.skipUnless(torch.cuda.is_available(), "需要 CUDA")
    def test_graph_replay(self):
        # Reuse a graph across changing data and masks, with short final
        # minibatches. The sequence also forces recapture at a new width.
        def run(graph):
            torch.manual_seed(37)
            agent = Agent("cuda", cuda_graph=graph)
            cases = [dict(kind="flat", speed=1.2, seed=123)]
            stats = []
            for caps in ((2., 2., 0., 0.), (0., 0., .5, .5), CAPS):
                policy = PolicyC(export(agent.actor), caps=caps)
                b = Sample(cases, policy, short=True, reuse_forward=True)
                stats.append(agent.update(b, caps))
            self.assertEqual(agent.graph is not None, graph)
            return stats, agent.actor.state_dict(), agent.critic.state_dict(), agent.optim.state_dict()

        torch.testing.assert_close(run(False), run(True), atol=0, rtol=0)

    def test_motion_innovation(self):
        # Uniform acceleration must not open the gate. Both signs and wheel
        # sides of a sudden change should yield identical gain.
        x = np.zeros((6, CHANNELS), dtype="f")
        x[:, [1, 2, 7, 8]] = np.arange(6)[:, None] * .02
        x[:, 5] = 4.
        self.assertEqual(native.c_innovation(x.ravel(), .125), 0.)
        for axis, step in ((1, .025), (2, .025), (7, .0125), (8, .0125)):
            for sign in (-1, 1):
                y = x.copy()
                y[-1, axis] += sign * step
                self.assertAlmostEqual(native.c_innovation(y.ravel(), .125), .5, places=5)
                y[-1, axis] += sign * step
                self.assertEqual(native.c_innovation(y.ravel(), .125), 1.)

    def test_gated_policy(self):
        policy = PolicyC.load(ROOT/"reference/rl-v3c2/B-0250.npz")
        case = dict(kind="step", seed=3, speed=1.2, mm=20., side="left", sharp=True)
        for kwargs in (dict(gate=True, scale=.2), dict(scale=-.1), dict(scale=1.1),
                       dict(gate=True, short=True), dict(gate=True, noise=np.zeros((1, 1600, 4), "f"))):
            with self.assertRaises(RuntimeError):
                Sample([case], policy, **kwargs)
        with self.assertRaises(RuntimeError):
            Sample([case], PolicyC(policy.weights, 200), gate=True)
        base = Sample([case], record=True)
        off = Sample([case], policy, record=True, scale=0.)
        self.assertEqual(base.trace.tobytes(), off.trace.tobytes())
        b = Sample([case, case], policy, gate=True, jobs=2)
        b.validate()
        np.testing.assert_array_equal(b._data[0], b._data[1])
        self.assertEqual(b.metrics[0], b.metrics[1])
        x = b.obs[0].reshape(-1, 6, CHANNELS)
        # Reconstruct every effective gain from the causal window alone.
        raw = np.array([native.c_innovation(frame.ravel(), .125) for frame in x])
        raw[:5] = 0.
        for i in range(1, len(raw)):
            raw[i] = max(raw[i], raw[i-1] * math.exp(-.01/.12))
        e = np.square(x[:, :, [5, 1, 2, 15, 19, 20]] * [3, 6, 6, 2, 1, 1]).sum(-1).max(-1)
        np.testing.assert_allclose(b.cost[0, :, 9], raw * e/(1+e), atol=1e-6)
        windows = b.wheel_correction(0)
        self.assertEqual(windows["before"]["nm2_s"], 0.)
        self.assertGreater(windows["obstacle"]["nm2_s"], 0.)
        self.assertAlmostEqual(windows["all"]["seconds"], 16., places=5)
        np.testing.assert_array_equal(b.delta[0, :5], 0.)

    def test_decrease_and_hold(self):
        case = scenarios("test", 910732, 1, start=117)[0]
        for sign in [-1, 1]:
            w = self.zero.weights.copy()
            w[-4:-2] = sign*.3
            b = Sample([case], PolicyC(w), record=True)
            b.validate()
            t = b.trace
            u, clip, applied = t[:, 1:3], t[:, 5:7], t[:, 21:23]
            delta = b.delta[0, t[:, 0].astype(int)//10000, :2]
            np.testing.assert_allclose(t[:, 9:11], np.where(delta == 0, u, clip+delta), atol=1e-8)
            mask = (np.abs(u) > np.abs(clip)+.8) & (abs(clip)>.8) & (u>0)
            self.assertGreater(mask.sum(), 10)
            if sign < 0:
                self.assertTrue(((abs(clip)<7.999) & mask).any())
                np.testing.assert_allclose((applied-clip)[mask], delta[mask], atol=1e-8)
            else:
                np.testing.assert_allclose((applied-clip)[mask], 0., atol=1e-8)
            self.assertLessEqual(abs(applied).max(), 8.)
            np.testing.assert_array_equal(b.obs[0, 1:, -4:][b.mask[0, 1:]],
                                          (b.delta[0, :-1]/CAPS)[b.mask[0, 1:]])

    def test_mirrors_and_privilege(self):
        torch.manual_seed(14)
        actor, critic = SymmetricMLP(), SymmetricMLP(True)
        for net, n in [(actor, INPUTS), (critic, INPUTS+PRIV)]:
            torch.nn.init.normal_(net.net[-1].weight, std=.04)
            x = torch.randn(16, n)
            torch.testing.assert_close(net.reflect(net.reflect(x)), x)
            y = net(x)
            expected = y if net.critic else y[:, [1,0,2,3]]*net.directions
            torch.testing.assert_close(net(net.reflect(x)), expected)
        b = Sample([self.step], PolicyC(export(actor)), short=True)
        obs = torch.from_numpy(b.obs[b.mask])
        mu = actor(obs).detach().numpy()
        np.testing.assert_allclose(mu, b.mean[b.mask], atol=2e-6)
        b.priv.fill(float("nan"))
        np.testing.assert_array_equal(mu, actor(obs).detach().numpy())
        self.assertIsNone(b.metrics[0]["pass"])

    def test_exploration_and_replay(self):
        torch.manual_seed(7)
        agent = Agent("cpu")
        cases = curriculum(80, 0, 3)
        noise = np.random.default_rng(7).standard_normal((3, 700, 4), dtype=np.float32)*agent.sigma()
        b = Sample(cases, self.zero, noise=noise, short=True, jobs=3)
        b.validate()
        first = agent.actor.net[0].weight.detach().clone()
        stats = agent.update(b, CAPS)
        self.assertTrue(math.isfinite(stats["kl"]))
        self.assertFalse(torch.equal(first, agent.actor.net[0].weight))
        self.assertEqual(stats["sigma"][0], stats["sigma"][1])
        self.assertTrue(all(.04 <= s <= .5 for s in stats["sigma"]))
        with tempfile.TemporaryDirectory(dir=ROOT/"run") as folder:
            path = Path(folder)/"c.npz"
            policy = PolicyC(export(agent.actor), 200, (2., 2., .02, .02), True)
            policy.save(path)
            a = Sample(cases, policy, short=True)
            c = Sample(cases, PolicyC.load(path), short=True, jobs=3)
            self.assertEqual(a.metrics, c.metrics)
            np.testing.assert_array_equal(a._data, c._data)
            np.testing.assert_array_equal(a.obs[:, 0, :-CHANNELS], 0.)
            self.assertEqual(a.mask.shape[1], 1400)
            self.assertEqual(a.delivered2[:, :, 2:].max(), 0.)

    def test_noise_density_and_returns(self):
        x, mu, std = torch.randn(3, 4), torch.randn(3, 4), torch.rand(4)+.1
        y = torch.distributions.Normal(mu, std).log_prob(x).sum(-1)
        torch.testing.assert_close(log_prob(x, mu, std)-2*math.log(2*math.pi), y)
        failed = dict(kind="step", seed=3, speed=2.9, sharp=True, side="left", mm=145.)
        b = Sample([dict(kind="flat", seed=0, speed=1.), failed], self.zero, short=True)
        r = reward(b, CAPS)
        self.assertFalse(b.failed[0])
        self.assertTrue(b.failed[1])
        self.assertLess(r[1, b.mask[1]][-1], -49.)
        self.assertGreater(r[0].sum(), r[1].sum())
        np.testing.assert_array_equal(r[~b.mask], 0.)

    def test_reward_rates(self):
        from check_c2 import check
        self.assertGreater(check()["speed_gain"], 1.)

    def test_inactive_actions(self):
        caps = (2., 2., 0., 0.)
        cases = curriculum(81, 0, 2)
        noise = np.random.default_rng(10).standard_normal((2, 700, 4), dtype=np.float32)*.2
        policy = PolicyC(self.zero.weights.copy(), caps=caps)
        b = Sample(cases, policy, noise=noise, short=True)
        models, reports = [], []
        for offset in (0., 100.):
            b.raw[..., 2:] += offset
            torch.manual_seed(55)
            agent = Agent("cpu")
            reports.append(agent.update(b, caps))
            models.append(agent)
            for k in ("value_loss", "explained_variance", "kl", "mean_rms"):
                self.assertTrue(math.isfinite(reports[-1][k]))
            self.assertEqual(len(reports[-1]["sigma"]), 2)
            torch.testing.assert_close(agent.log_std[1:], torch.full((2,), math.log(.20)))
            np.testing.assert_array_equal(agent.actor.net[-1].weight[2:].detach().numpy(), 0.)
            np.testing.assert_array_equal(agent.actor.net[-1].bias[2:].detach().numpy(), 0.)
        self.assertEqual(reports[0], reports[1])
        np.testing.assert_array_equal(export(models[0].actor), export(models[1].actor))
        np.testing.assert_array_equal(export(models[0].critic), export(models[1].critic))

    def test_resume(self):
        from types import SimpleNamespace
        from train_c import train

        with tempfile.TemporaryDirectory(dir=ROOT/"run") as d:
            root = Path(d)
            def run(name, n, previous=None):
                train(SimpleNamespace(jobs=1, episodes=2, device="cpu", seed=345,
                                      trim=False, gimbal=0., wheel=2., hz=100, difficulty=.9,
                                      updates=n, out=root/name, resume=previous))
            run("whole", 2)
            run("first", 1)
            run("rest", 2, root/"first")
            for filename in ("batch-0001.metrics", "batch-0001.json"):
                self.assertEqual((root/"whole"/filename).read_bytes(), (root/"rest"/filename).read_bytes())
            a, b = (torch.load(root/k/"training.pt", weights_only=True) for k in ("whole", "rest"))
            for key in ("actor", "critic", "log_std", "optimizer", "cpu"):
                torch.testing.assert_close(a[key], b[key], atol=0, rtol=0)
            self.assertEqual(a["rng"], b["rng"])
            with self.assertRaises(ValueError):
                run("invalid", 1, root/"first")

    def test_stream(self):
        s = curriculum(20261223, 0, 48)
        self.assertEqual(s[5:17], curriculum(20261223, 5, 12))
        self.assertEqual(len(set(x["seed"] for x in s)), 48)
        self.assertEqual(sum(x["kind"] in ("flat", "wave", "uphill", "downhill") for x in s), 12)
        self.assertTrue(set(x["seed"] for x in s).isdisjoint(x["seed"] for x in scenarios("dev",81021,48)))


if __name__ == "__main__":
    os.environ.setdefault("CUBLAS_WORKSPACE_CONFIG", ":4096:8")
    unittest.main()
