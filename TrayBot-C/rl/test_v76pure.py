"""课程、时钟和隔离回归。手柄对照走旧的逐毫秒复测入口。"""

import json
import unittest
from collections import Counter

import numpy as np
import v76_native
from v76pure_course import QUOTA, STAGES, plan
from v76pure_sample import CHASSIS, TRAY, Sampler, inputs, metrics

ZERO = np.zeros(CHASSIS, "f")
DECK = np.zeros(TRAY, "f")


def plane(**kw):
    return dict(
        {
            "seed": 1650000010,
            "kind": "flat",
            "mode": "fixed_mass",
            "height": 830,
            "fixed": True,
            "seconds": 4,
            "tilt": 0.0,
            "speed": 0.0,
            "challenge": {},
        },
        **kw,
    )


def compare(w, command, sport, half, *, axes=None):
    """Check all complete 20 ms windows until the first termination."""
    opts = {"half": half, "sport": sport}
    raw = command if axes is None else axes
    i = np.flatnonzero(np.r_[True, (np.diff(raw, axis=0) != 0).any(axis=1)])
    s = plane(
        **opts,
        seconds=len(raw) * 0.01,
        source="command" if axes is None else "axes",
        knots=[[10 * int(j), *raw[j]] for j in i],
    )
    pool = Sampler([s])
    base = dict(s, speed=1.2, pure=True)
    report, x = v76_native.fixed_eval(".", json.dumps(base), w, command)
    end = json.loads(report)["end"]
    chunks = []
    for j in range(0, len(command) // 2, 512):
        a = pool.collect(w, count=min(512, len(command) // 2 - j))[0]
        chunks.append(a)
        if metrics(a)["end"].any():
            break
    rows = np.concatenate(chunks)
    m = metrics(rows)
    n = len(x) // 20
    assert n > 0
    # Match stops too. Do not let automatic resets pad a failed trial.
    assert np.flatnonzero(m["end"])[0] + 1 == (len(x) + 19) // 20
    assert m["end"][n - 1] == 1 if end == "time" else m["end"][(len(x) - 1) // 20] > 1
    x = x[: n * 20]
    raw_error = abs(x[:, 6:8] - command[: 2 * n].repeat(10, axis=0)).reshape(n, 20, 2).mean(1)
    error = abs(x[:, 6:8] - x[:, 8:10]).reshape(n, 20, 2).mean(1)

    def pair(a, b):
        return np.stack([m[a][:n], m[b][:n]], 1)

    checks = [
        (pair("raw_v", "raw_w"), command[: 2 * n : 2]),
        (pair("mid_raw_v", "mid_raw_w"), command[1 : 2 * n : 2]),
        (pair("ref_v", "ref_w"), x[::20, 8:10]),
        (pair("mid_ref_v", "mid_ref_w"), x[10::20, 8:10]),
        (pair("v", "yaw"), x[19::20, 6:8]),
        (pair("ev", "ew"), error),
        (pair("raw_ev", "raw_ew"), raw_error),
        (pair("heading", "parked"), x[::20, 24:26]),
    ]
    for a, b in checks:
        np.testing.assert_array_equal(a, b.astype("f"))
    return {
        "half": half,
        "sport": sport,
        "end": end,
        "ms": len(x),
        "windows": n,
        "raw_v": float(raw_error[:, 0].mean()),
        "raw_w": float(raw_error[:, 1].mean()),
        "ref_v": float(error[:, 0].mean()),
        "ref_w": float(error[:, 1].mean()),
        "midchanges": int((command[1 : 2 * n : 2] != command[: 2 * n : 2]).any(axis=1).sum()),
    }


class TestPure(unittest.TestCase):
    def test_quota(self):
        seeds = set()
        for stage in STAGES:
            quota = QUOTA["flat" if stage.endswith("a") else "road"]
            rows = [s for i in range(5) for s in plan(stage, i, stream=9)]
            self.assertEqual(Counter(s["group"] for s in rows), quota)
            for g in quota:
                self.assertEqual(
                    len({(s["mode"], s["height"]) for s in rows if s["group"] == g}), 10
                )
            for s in rows:
                self.assertNotIn(s["seed"], seeds)
                seeds.add(s["seed"])
                self.assertEqual(stage.startswith("1"), s["fixed"])
                if s["kind"] == "arena":
                    self.assertNotEqual(s["station_order"], sorted(s["station_order"]))
                if not s["fixed"]:
                    self.assertFalse("follow" in s or "wave" in s)
        self.assertEqual(plan("1a", 8), plan("1a", 8))
        self.assertTrue(seeds.isdisjoint(s["seed"] for s in plan("1a", 0)))
        for g in ("hold", "positive", "negative", "restart"):
            rows = [s for i in range(5) for s in plan("1a", i) if s["task"] == g]
            self.assertEqual(len({(r["height"], r["mode"]) for r in rows}), 10)

    def test_free_start(self):
        for stream in (0, 1, 2, 9):
            rows = [s for bank in range(5) for s in plan("2a", bank, 0, stream)]
            self.assertEqual(Counter(s["group"] for s in rows), QUOTA["flat"])
            by_seed = {s["seed"]: s for s in rows}
            paired = 0
            for s in rows:
                self.assertLessEqual(abs(s["speed"]), 0.4)
                self.assertLessEqual(abs(s.get("yaw", 0)), 0.15)
                self.assertLessEqual(np.linalg.norm(s.get("push", [0, 0])), 0.16)
                if "knots" in s:
                    cmd = np.array(s["knots"])[:, 1:]
                    if s.get("source") == "axes":
                        limits = [1.9, 2.0] if s["sport"] else [1.2, 0.6]
                        cmd = np.maximum(abs(cmd) - 0.12, 0) / 0.88 * limits
                    self.assertLessEqual(abs(cmd[:, 0]).max(), 0.4)
                    self.assertLessEqual(abs(cmd[:, 1]).max(), 0.15 + 1e-8)
                if "pair" in s:
                    paired += 1
                    other = by_seed[s["pair"]]
                    self.assertEqual(
                        s, dict(other, task="unforced", push=[0, 0], seed=s["seed"], pair=s["pair"])
                    )
            self.assertEqual(paired, 6)
            pushes = [s for s in rows if s["task"] == "push"]
            self.assertEqual(sum(2000 <= s["onset_ms"] < 3000 for s in pushes), 12)
            self.assertEqual(sum(3900 <= s["onset_ms"] < 8900 for s in pushes), 18)
            hard = [s for bank in range(5) for s in plan("2a", bank, 1, stream)]
            self.assertEqual(set(by_seed), {s["seed"] for s in hard})
            self.assertGreaterEqual(max(abs(s["speed"]) for s in hard), 3)
            self.assertGreater(max(np.linalg.norm(s.get("push", [0, 0])) for s in hard), 3)

    def test_cold_start_censored(self):
        from v76pure_audit import first_attempts

        specs = [plane(fixed=False, seconds=n, task="hold", group="park") for n in (1, 4)]
        rows = Sampler(specs).collect(ZERO, DECK, count=100)
        short, long = first_attempts(specs, rows)
        self.assertEqual((short["end"], short["reached_2"]), ("time", 0))
        self.assertAlmostEqual(short["seconds"], 1)
        self.assertEqual((long["end"], long["reached_2"]), ("bank", 1))

    def test_inputs(self):
        # Include a mid-decision reversal, dead zone, diagonal and key-up stop.
        axes = np.zeros((400, 2))
        axes[1:20] = [0.12, -0.11]
        axes[31:100] = [1, -1]
        axes[100:151] = [-0.56, 0.34]
        axes[151:245] = [-1, 1]
        for sport in (False, True):
            limits = [1.9, 2.0] if sport else [1.2, 0.6]
            command = np.sign(axes) * np.maximum(0, (abs(axes) - 0.12) / 0.88) * limits
            for half in (False, True):
                compare(np.load("reference/rl-v76/r-flat/ema.npy"), command, sport, half, axes=axes)
        # A command already in m/s or rad/s must NOT get another dead zone.
        k = [[0, 0, 0], [10, 0.06, -0.09]]
        r = Sampler([plane(knots=k), plane(knots=[[0, 0, 0]])]).collect(ZERO, count=3)
        m = metrics(r)
        np.testing.assert_array_equal(inputs(r)["chassis"][0, 0], inputs(r)["chassis"][1, 0])
        self.assertAlmostEqual(m["mid_raw_v"][0, 0], 0.06)
        self.assertLess(m["mid_ref_v"][0, 0], 0.06)
        self.assertLess(m["mid_ref_w"][0, 0], 0)
        self.assertNotEqual(inputs(r)["chassis"][0, 1, 115], 0)
        with self.assertRaises(RuntimeError):
            Sampler([plane(knots=[[0, 1.9, 2.0]])])
        with self.assertRaises(RuntimeError):
            Sampler([plane(knots=[[0, 0, 0], [15, 1, 0]])])

    def test_script_is_already_shaped(self):
        s = plane(speed=3.0, yaw=0.6, maneuver="slalom", seconds=10)
        w = np.load("reference/rl-v76/r-flat/ema.npy")
        r = Sampler([s]).collect(w, count=500)[0]
        m = metrics(r)
        for prefix in ("", "mid_"):
            for axis in ("v", "w"):
                np.testing.assert_array_equal(m[prefix + "raw_" + axis], m[prefix + "ref_" + axis])
        self.assertGreater(m["v"].max(), 2.5)
        self.assertGreater(m["ref_w"].max(), 0.5)
        # Free and fixed policies must agree on a mid-hold manual command.
        k = [[0, 0, 0], [10, 1.9, -2.0], [300, 0, 0]]
        spec = plane(knots=k, sport=True)
        fixed = Sampler([spec]).collect(ZERO, count=10)
        free = Sampler([dict(spec, fixed=False)]).collect(ZERO, DECK, count=10)
        for name in ("mid_ref_v", "mid_ref_w", "raw_v", "raw_w"):
            np.testing.assert_array_equal(metrics(fixed)[name], metrics(free)[name])

    def test_hold_and_reset(self):
        for half in (False, True):
            p = Sampler([plane(seconds=1, half=half)])
            a = p.collect(ZERO, count=51)
            m = metrics(a)
            np.testing.assert_array_equal(m["ticks"], 10)
            np.testing.assert_array_equal(m["end"][0, 48:], [0, 1, 0])
            b = inputs(a)
            np.testing.assert_array_equal(b["state"][:, 1:50], b["following"][:, :49])
            np.testing.assert_array_equal(b["chassis"][:, 0], b["chassis"][:, 50])
            self.assertTrue(b["following"][0, 49].any())
            self.assertEqual(metrics(p.collect(ZERO, count=2, bank_end=True))["end"][0, -1], 1)
            for bad in [np.append(ZERO, np.float32(1)), np.full_like(ZERO, np.nan)]:
                with self.assertRaises(RuntimeError):
                    p.collect(bad)
            with self.assertRaises(RuntimeError):
                p.collect(ZERO, DECK)

    def test_privilege_and_ball(self):
        # Changed payload/friction/offset touch privileged channels, not the initial actor.
        r = Sampler(
            [
                plane(fixed=False),
                plane(
                    fixed=False,
                    challenge={"wheel_mu": 0.2, "payload_kg": 2.0},
                    offset=[0.02, 0.0],
                    drop=1.0,
                ),
            ]
        ).collect(ZERO, DECK, count=4)
        b = inputs(r)
        for key in ("chassis", "tray"):
            np.testing.assert_array_equal(b[key][0, 0], b[key][1, 0])
        self.assertFalse(np.array_equal(b["state"][0, 0], b["state"][1, 0]))
        self.assertTrue((metrics(r)["missing"][1] == 1).all())
        self.assertEqual(metrics(r)["missing"][0, -1], 0)
        self.assertEqual(metrics(r)["missing"][0, 0], 1)
        with self.assertRaises(RuntimeError):
            Sampler([plane(fixed=False, follow=1.0)])
        with self.assertRaises(RuntimeError):
            Sampler([plane(kind="arena", spawn=1, station_order=[1, 1, 2, 4, 5])])

    def test_park_and_reward(self):
        from v76pure_reward import score

        a = Sampler([plane(knots=[[0, 0, 0], [410, 0.7, 0.4]])]).collect(ZERO, count=25)
        m = metrics(a)
        # The set point changes between policy decisions, not before its arrival.
        self.assertEqual(m["parked"][0, 20], 1)
        self.assertEqual(m["parked"][0, 21], 0)
        self.assertEqual(m["raw_v"][0, 20], 0)
        self.assertGreater(m["mid_raw_v"][0, 20], 0.6)
        self.assertLess(m["mid_ref_v"][0, 20], 0.01)
        y = score(a)
        m["raw_ev"][:] = 3.0
        m["raw_ew"][:] = 2.0
        np.testing.assert_array_equal(y, score(a))
        m["ev"][:] += 1.0
        self.assertTrue(np.all(score(a) < y))
        m["end"][:] = 2.0
        self.assertTrue(np.all(score(a) < 0))

    def test_exploration(self):
        from v76pure_sample import exploration_scale

        for stage in STAGES:
            specs = [s for i in range(5) for s in plan(stage, i, stream=9)]
            factors = exploration_scale(specs)
            np.testing.assert_array_equal(factors[..., 2:], 1)
            for s, scale in zip(specs, factors, strict=True):
                quiet = s["task"] in ("hold", "positive", "negative", "early", "delayed")
                np.testing.assert_array_equal(scale[..., :2], 1 / 16 if quiet else 1)

    def test_exploration_likelihood(self):
        import torch
        from v7 import logprob
        from v76 import Actor
        from v76pure_sample import exploration_std

        actor = Actor()
        scale = torch.tensor([[1 / 16, 1 / 16], [1, 1]])
        initial = exploration_std(actor, scale, wheels=True).detach()
        torch.testing.assert_close(initial, torch.tensor([[0.011875, 0.0175], [0.19, 0.28]]))
        with torch.no_grad():
            actor.log_std.copy_(torch.tensor([0.02, 0.04]).log())
        new = exploration_std(actor, scale, wheels=True)
        torch.testing.assert_close(new, torch.tensor([[0.01, 0.01], [0.02, 0.04]]))
        # Exercise a change across the floor. Compare against the exact Gaussian ratio.
        mu = torch.zeros_like(new)
        a = initial * torch.tensor([0.2, -0.15])
        ref = torch.distributions.Normal
        expected = (ref(mu, new).log_prob(a) - ref(mu, initial).log_prob(a)).sum(-1)
        torch.testing.assert_close(logprob(mu, a, new) - logprob(mu, a, initial), expected)
        new[0].sum().backward()
        torch.testing.assert_close(actor.log_std.grad, torch.zeros(2))
        tray = Actor(True)
        with torch.no_grad():
            tray.log_std.fill_(-10)
        torch.testing.assert_close(
            exploration_std(tray, scale, wheels=False), 0.002 * scale
        )

    def test_group_kl(self):
        import torch
        from v76 import Actor
        from v76pure_ppo import guarded_step
        from v76pure_sample import exploration_std

        actor = Actor()
        obs = torch.zeros(32, 134)
        scale = torch.ones(32, 2)
        scale[0] = 1 / 16
        masks = [torch.ones(32), scale[:, 0] < 1, torch.zeros(32)]
        opt = torch.optim.SGD(actor.parameters(), lr=0.004)
        with torch.no_grad():
            mu = actor(obs)
            sigma = exploration_std(actor, scale, wheels=True)
        # A rare low-noise lane exceeds the threshold while the batch mean passes.
        bias = actor.net[-1].bias
        bias.grad = torch.tensor([1.0, 0.0])
        assert (0.5 * (0.004 / sigma[:, 0]).square()).mean() < 0.005
        initial, final, halves = guarded_step(
            actor, opt, obs, mu, mu, sigma, scale, masks, wheels=True
        )
        self.assertGreater(initial, 0.005)
        self.assertLessEqual(final, 0.005)
        self.assertGreater(halves, 0)
        self.assertEqual(opt.param_groups[0]["lr"], 0.004)
        previous = actor.export().copy()
        bias.grad.fill_(float("nan"))
        with self.assertRaises(FloatingPointError):
            guarded_step(actor, opt, obs, mu, mu, sigma, scale, masks, wheels=True)
        np.testing.assert_array_equal(actor.export(), previous)

    def test_gap(self):
        a = Sampler([plane(fixed=False, occlusion=[200, 350, 3]), plane(fixed=False)])
        x = a.collect(ZERO, DECK, count=25)
        mask = metrics(x)["missing"]
        self.assertEqual(mask[0, 7], 0)
        self.assertEqual(mask[0, 16], 1)
        self.assertEqual(mask[0, 23], 0)
        self.assertEqual(mask[1, 16], 0)
        # A scan fault cannot affect chassis observations with the same physical motion.
        np.testing.assert_array_equal(inputs(x)["chassis"][0], inputs(x)["chassis"][1])
        for cycle in range(3):
            rows = [
                s
                for i in range(5)
                for s in plan("1b", cycle * 5 + i)
                if s["task"] == "brake" and s["deck"] == "reverse" and abs(s["speed"]) >= 2.5
            ]
            self.assertGreaterEqual(len(rows), 2)

    def test_relative_ball_motion(self):
        from v76pure_reward import score

        for half in (False, True):
            # Tilt the tray one way and then reverse it. Compare outward-only
            # speed against radial travel on monotone segments away from zero.
            noise = np.zeros((1, 50, 4), "f")
            noise[:, :20, 2] = 0.3
            noise[:, 20:, 2] = -0.6
            rows = Sampler([plane(fixed=False, half=half)]).collect(ZERO, DECK, noise=noise)[0]
            m = metrics(rows)
            self.assertFalse(m["end"].any())
            self.assertTrue(np.all(m["ball_rms"] <= m["ball_peak"]))
            dr = np.diff(m["ball"]) / 0.02
            np.testing.assert_allclose(m["outward"][15:20], dr[14:19], atol=0.004)
            self.assertTrue(np.all(dr[39:49] < 0))
            np.testing.assert_array_equal(m["outward"][40:], 0)
            before = score(rows, True)
            fixed = score(rows)
            m["outward"][:] = 0
            self.assertTrue(np.all(score(rows, True)[15:20] > before[15:20]))
            np.testing.assert_array_equal(score(rows), fixed)

    def test_push_relaxes_only_quiet_cost(self):
        from v76pure_reward import terms

        rows = Sampler([plane(fixed=False)]).collect(ZERO, DECK, count=30)[0]
        m = metrics(rows[-1:].repeat(3, axis=0))
        self.assertTrue(m["parked"].all())
        m["v"][:] = [0, 0.08, -0.16]
        m["rate"][:] = [0, 0.1, 0.2]
        m["joint_rate"][:] = 0.1
        m["ball_peak"][:] = [0.03, 0.035, 0.11]
        cost = terms(m, True)
        self.assertTrue(np.all(np.diff(cost["tray"]) > 0))
        self.assertTrue(np.all(cost["park"] == cost["park"][0]))
        np.testing.assert_array_equal(cost["excess"][:2], 0)
        self.assertLess(cost["excess"][-1], 0)
        m["parked"][:] = 0
        free = terms(m, True)
        self.assertTrue(np.all(free["tray"] == free["tray"][0]))

    def test_action(self):
        n = np.zeros((1, 3, 4), "f")
        n[0, 0] = [2.0, 0.6, -0.1, 0.3]
        p = Sampler([plane(fixed=False)])
        a = p.collect(ZERO, DECK, noise=n)
        b = inputs(a)
        np.testing.assert_allclose(b["action"], n)
        np.testing.assert_allclose(b["wheel"], np.tanh(n[..., :2] * 0.5), atol=1e-6)
        np.testing.assert_allclose(b["tray"][..., 27:29], b["wheel"])
        np.testing.assert_allclose(b["chassis"][:, 1:, 17:19], b["wheel"][:, :-1])
        m = metrics(a)
        self.assertLessEqual(m["wheel_peak"].max(), 8.0)
        self.assertLessEqual(m["deck_peak"].max(), 4.0)
        self.assertEqual(m["wheel_peak"][0, 0], 8.0)


if __name__ == "__main__":
    unittest.main()
