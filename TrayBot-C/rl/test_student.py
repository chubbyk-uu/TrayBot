"""学生独立推理、时序和真值隔离测试。"""
import unittest

import numpy as np
import torch

from benchmark_student import replay, scenarios, tape
from jitter import measure
from student import CAPS, CHANNELS, FRAMES, HISTORY, INPUTS, SIZE, STRIDE_MS, Student, native, sample

CASE = dict(kind="flat", speed=1.2, seed=940001)


class TestStudent(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        torch.manual_seed(940000)
        torch.set_num_threads(1)
        cls.net = Student()
        cls.weights = cls.net.export()

    def test_mirror_and_inference(self):
        x = torch.randn(256, INPUTS)
        m = self.net.reflect(x)
        self.assertTrue(torch.equal(x, self.net.reflect(m)))
        a = native.student_infer(self.weights, x.numpy())
        b = native.student_infer(self.weights, m.numpy())
        np.testing.assert_allclose(a, b[:, [1, 0, 2, 3]]*[1, 1, 1, -1], atol=2e-6, rtol=0)
        self.assertLess(np.max(abs(a-self.net(x).detach().numpy())), 2e-5)
        self.assertTrue(np.all(np.abs(a) <= 1))
        self.assertEqual((FRAMES-1)*STRIDE_MS, 20)

    def test_closed_loop(self):
        for hz in (200, 250, 500):
            with self.subTest(hz=hz):
                period = 1000//hz
                rows, batch, log = sample([CASE], self.weights, hz, trace=True)
                n = rows[0]["decisions"]
                self.assertEqual(log.shape[1], 39)
                self.assertAlmostEqual(max(abs(log[:, 36])), rows[0]["road"]["max_abs_y_m"])
                data = batch[0, :n]
                x = data[:, :INPUTS]
                np.testing.assert_array_equal(log[:, 0], np.arange(len(log))*1000)
                np.testing.assert_array_equal(x[:, HISTORY-CHANNELS+37:HISTORY-CHANNELS+41],
                                              np.tile((np.arange(n)*period % 2)[:, None], (1, 4)))
                action = native.student_infer(self.weights, np.ascontiguousarray(x))
                np.testing.assert_array_equal(data[:, -4:], action)
                np.testing.assert_array_equal(log[:, 1:5], (action*CAPS)[np.arange(len(log))//period])
                np.testing.assert_array_equal(log[1:, 13:17], log[:-1, 9:13])
                np.testing.assert_array_equal(x[:, HISTORY-CHANNELS+26:HISTORY-CHANNELS+30],
                                              (log[::period, 13:17]/CAPS).astype("f"))
                self.assertFalse(batch[0, n:].any())
                self.assertEqual(n, (len(log)+period-1)//period)
                self.assertGreater(n, 10)
                self.assertLess(np.max(abs(self.net(torch.tensor(x)).detach().numpy()-action)), 2e-5)

    def test_replay_half_and_mask(self):
        specs = [CASE, dict(CASE, half=True, jitter_us=1500, drop=.1, lag_ms=3)]
        a, x, _ = sample(specs, self.weights, 250, jobs=2)
        b, y, _ = sample(specs, self.weights, 250, reuse_forward=False)
        self.assertEqual(a, b)
        np.testing.assert_array_equal(x, y)
        self.assertEqual(a[1]["counts"]["motor"], a[1]["ticks"])
        self.assertIn(a[1]["counts"]["physics"], [2*a[1]["ticks"], 2*a[1]["ticks"]-1])
        _, z, _ = sample([CASE], self.weights, 250, ema=False)
        self.assertFalse(z[:, :, HISTORY+6:INPUTS].any())
        self.assertTrue(x[:, :, HISTORY+6:INPUTS].any())

    def test_isolation(self):
        other = dict(CASE, kind="step", mm=15, length=.2, seed=960041, challenge={"payload_kg": 1.},
                     lag_ms=3, teacher=[99]*4, critic=[-2]*50)
        _, batch, _ = sample([CASE, other, dict(CASE, height=970, mode="linear_density")],
                             self.weights, 200, jobs=2)
        # Nominal properties are observable, the actual extra load is not.
        np.testing.assert_array_equal(batch[0, 0, HISTORY:HISTORY+4], batch[1, 0, HISTORY:HISTORY+4])
        self.assertNotEqual(batch[0, 0, HISTORY], batch[2, 0, HISTORY])
        self.assertEqual(batch[2, 0, HISTORY+1], 1.)
        # A changed plant can change subsequent measurements. Re-evaluate an identical
        # observed vector independently of all simulator and auxiliary buffers.
        saved = batch[:, 0, :INPUTS].copy()
        want = batch[:, 0, -4:].copy()
        batch.fill(np.nan)
        np.testing.assert_array_equal(native.student_infer(self.weights, saved), want)

    def test_timing_replay(self):
        cases = scenarios()[:1]
        requests, expected = tape(cases, 1)
        for hz in (200, 250):
            x, timing = replay(cases, requests, expected, 1, hz, self.weights, latency=True)
            self.assertEqual(x.shape, (1, 16*hz, INPUTS+4))
            self.assertEqual(timing.shape, (16000, 2))
            self.assertTrue(np.isfinite(timing).all())
            self.assertTrue(np.all(timing[:, 0] >= 0))
            self.assertTrue(x[0, :, INPUTS:].any())
            self.assertGreater(abs(x[0, :, HISTORY-CHANNELS+3]).max(), .1)
        with self.assertRaises(RuntimeError):
            replay(cases, requests[:, :-1].copy(), expected, 1, 200, self.weights)

    def test_jitter_spectrum(self):
        cols = {}
        width = 0
        for name, size in (("t", 1), ("body", 3), ("tray", 3), ("ball_truth", 2),
                           ("body_gyro", 3), ("tray_gyro", 3), ("rates", 4),
                           ("applied", 4), ("previous", 4)):
            cols[name] = slice(width, width+size)
            width += size
        data = np.zeros((1000, width))
        ticks = np.arange(1000)
        data[:, 0] = 1000*ticks
        for name in ("body", "tray"):
            data[:, cols[name].start] = 2000*(ticks//2)
        sine = np.sin(2*np.pi*80*ticks/1000)
        data[:, cols["applied"].start] = 1+sine
        data[:, cols["rates"].start] = 2
        data[:, cols["previous"]] = np.roll(data[:, cols["applied"]], 1, axis=0)
        r, power = measure(data, cols, 0)
        self.assertEqual(r["left_peak_hz"], 80)
        self.assertAlmostEqual(r["left_hf"], np.sqrt(.5), places=5)
        self.assertAlmostEqual(r["left_ac"], np.sqrt(.5))
        self.assertAlmostEqual(r["positive_J"], 2)
        self.assertEqual(power.shape, (501, 5))

    def test_demo_alignment(self):
        from bc_data import plan, check_split, verify
        pilots = plan("pilot", 1)
        check_split(pilots+plan("train", 8)+plan("valid", 1))
        with self.assertRaises(ValueError):
            check_split([pilots[0], pilots[0]])
        # Roll estimates must match even with asynchronous optics and unilateral contact.
        result = verify(pilots[-2:], 2, 200)
        self.assertEqual(result["decisions"], 6400)
        self.assertGreater(result["lagged"], 0)
        self.assertGreater(result["clipped"], 0)

    def test_stationary_trace(self):
        rows, _, log = sample([CASE], self.weights, 250, trace=True, stand=True)
        r = rows[0]
        self.assertNotIn("road", r)
        self.assertAlmostEqual(1000*np.linalg.norm(log[:, 17:19], axis=1).max(), r["ball_peak_mm"])
        self.assertAlmostEqual(np.rad2deg(log[:, 19]).max(), r["max_tilt_deg"])

    def test_bc_label_masks(self):
        from bc_data import masks
        f = dict(status=np.array([2, 2, 2, 1, 3, 4, 5, 6, 7, 2, 2]), submitted=np.ones(11),
                 blend=np.ones(11), guarded=np.zeros(11), limited_mode=np.zeros(11),
                 degraded=np.zeros(11), recovery=np.zeros((11, 5)))
        f["recovery"][1:3, 0] = 1
        f["limited_mode"][2] = 1
        f["blend"][9] = .75
        f["submitted"][10] = 0
        clean, recovery, protected = masks(f)
        self.assertEqual(np.flatnonzero(clean).tolist(), [0])
        self.assertEqual(np.flatnonzero(recovery).tolist(), [1])
        self.assertEqual(np.flatnonzero(protected).tolist(), [2])

    def test_torque_ablation(self):
        from bc import group_mask, masked_columns
        axes = [i*CHANNELS+j for i in range(FRAMES) for j in range(26, 30)]
        ema = [HISTORY+i for i in (9, 10, 16, 17)]
        self.assertEqual(masked_columns("ema"), axes)
        self.assertEqual(masked_columns("none"), axes+ema)
        for mode in ("full", "drop"):
            self.assertEqual(masked_columns(mode), [])
        data = torch.randn(8, INPUTS+4)
        changed = data.clone()
        group_mask(changed, torch.arange(8) % 2 == 0)
        expected = data.clone()
        expected[1::2, axes] = 0
        self.assertTrue(torch.equal(changed, expected))
        for mode in ("ema", "none"):
            net = Student()
            blocked = masked_columns(mode)
            x = data[:, :INPUTS].clone()
            x[:, blocked] = 0
            with torch.no_grad():
                net.net[0].weight[:, blocked] = 0
            net(x).sum().backward()
            self.assertFalse(net.net[0].weight.grad[:, blocked].any())
            w = net.export()
            a = native.student_infer(w, x.numpy())
            x[:, blocked] = 3
            np.testing.assert_array_equal(a, native.student_infer(w, x.numpy()))

    def test_heading(self):
        col = HISTORY-CHANNELS+6
        for hz in (200, 250, 500):
            x = np.zeros((2*hz+1, INPUTS), "f")
            x[:hz, col] = 1
            y = native.student_heading(x, hz)
            self.assertEqual(y[0], 0)
            self.assertAlmostEqual(y[1], -1.2*np.expm1(-.5/hz)/.25)
            self.assertEqual(y[hz], 1)
            self.assertAlmostEqual(y[-1], np.exp(-.5))
            np.testing.assert_array_equal(native.student_heading(-x, hz), -y)
        with self.assertRaises(ValueError):
            native.student_heading(x, 0)

    def test_heading_deployment(self):
        torch.manual_seed(1234)
        bare = Student().export()
        torch.manual_seed(1234)
        model = Student(heading=True)
        np.testing.assert_array_equal(bare, model.export()[:SIZE])
        self.assertFalse(model.export()[SIZE:].any())
        a, x, _ = sample([CASE], bare, 200)
        b, y, _ = sample([CASE], model.export(), 200)
        self.assertEqual(a, b)
        np.testing.assert_array_equal(x, np.delete(y, INPUTS, axis=2))
        with torch.no_grad():
            model.net[0].weight[:, -1].normal_(std=.08)
        w = model.export()
        x = torch.randn(256, INPUTS+1)
        reflected = model.reflect(x)
        self.assertTrue(torch.equal(reflected[:, -1], -x[:, -1]))
        expected = model(x).detach().numpy()
        np.testing.assert_allclose(native.student_infer(w, x.numpy()), expected, atol=2e-5, rtol=0)
        mirrored = native.student_infer(w, reflected.numpy())
        np.testing.assert_allclose(mirrored[:, [1, 0, 2, 3]]*[1, 1, 1, -1], expected, atol=2e-5, rtol=0)
        for hz in (200, 250):
            rows, states, _ = sample([CASE, dict(CASE, half=True)], w, hz, jobs=2)
            for row, data in zip(rows, states):
                d = data[:row["decisions"]]
                history = native.student_heading(d[:, :INPUTS].copy(), hz)
                np.testing.assert_array_equal(d[:, INPUTS], history)
                np.testing.assert_array_equal(d[:, -4:], native.student_infer(w, d[:, :-4].copy()))

    def test_shadow_replay_and_isolation(self):
        from bc_data import plan
        from shadow import collect, verify_student, verify_teacher
        pilot = plan("pilot", 1)[-2:]
        rows = verify_teacher(pilot, 2)
        self.assertGreater(sum(r["clipped"] for r in rows), 0)
        self.assertGreater(sum(r["lagged"] for r in rows), 0)
        self.assertEqual(sum(r["odd"] for r in rows), 3200)
        cases = [pilot[0], dict(pilot[1], spec=dict(pilot[1]["spec"], half=True))]
        checked = verify_student(cases, self.weights, 2)
        self.assertTrue(all(r["different"] for r in checked))
        a = collect(cases, self.weights, 1, record=False)
        b = collect(cases, self.weights, 2)
        self.assertFalse(a.path.size)
        np.testing.assert_array_equal(a.labels, b.labels)
        for i, r in enumerate(b.rows):
            self.assertFalse(b.labels[i, r["decisions"]:].any())
            self.assertFalse(b.path[i, r["counts"]["physics"]:].any())
        with self.assertRaises(RuntimeError):
            collect(pilot, self.weights, 1, replay=np.zeros((2, 15999, 4)))

    def test_handover(self):
        from bc_data import plan
        from e0 import rollout
        from shadow import collect
        pilot = plan("pilot", 1)[-1]
        cases = [pilot, dict(pilot, spec=dict(pilot["spec"], half=True))]
        for hz in (500, 200):
            _, ref, cols = rollout(cases, 2, 0 if hz == 500 else 200, limited=hz == 200)
            actual = collect(cases, self.weights, 2, switches=[(0, hz)]*2)
            for i, row in enumerate(actual.rows):
                self.assertFalse(row["pass"])
                self.assertEqual(row["teacher_hz"], hz)
                self.assertEqual(row["handover_ms"], 0)
                self.assertEqual(row["end"], "time")
                for key in ("qpos", "qvel", "request", "limited", "applied"):
                    np.testing.assert_array_equal(actual.trajectory(i)[key][::i+1], ref[i, :, cols[key]])
        for settings in ([(2, 200)], [(0, 250)], [(-5, 500)], [(16000, 500)], [(0, 200)]*2):
            with self.assertRaises(RuntimeError):
                collect([pilot], self.weights, 1, switches=settings)

    def test_partial_handover(self):
        from dagger import training_rows
        from shadow import collect
        from diagnose_dagger import modes, peak

        case = dict(id="test", spec=CASE)
        bits = [1, 2, 4, 8]
        t = 50
        base = collect([case], self.weights, 1)
        run = collect([case]*4, self.weights, 4, switches=[(t, 200)]*4, teacher_masks=bits)
        for i, bit in enumerate(bits):
            r = run.rows[i]
            self.assertFalse(r["pass"])
            self.assertEqual(r["teacher_mask"], bit)
            np.testing.assert_array_equal(run.path[i, :t], base.path[0, :t])
            f = run.label(i)
            with self.assertRaises(ValueError):
                training_rows(run.states[i], f, r)
            n = r["decisions"]
            expected = modes(run.states[i, :n, -4:]*CAPS.astype(float))
            expected[t//5:, i] = modes(f["request"])[t//5:, i]
            v = run.trajectory(i)
            np.testing.assert_allclose(modes(v["request"][::5]), expected, atol=1e-12, rtol=0)
            np.testing.assert_array_equal(v["request"][t+1:t+5], np.tile(v["limited"][t], (4, 1)))
        for mask, hz in ((0, 200), (16, 200), (2, 500)):
            with self.assertRaises(RuntimeError):
                collect([case], self.weights, 1, switches=[(0, hz)], teacher_masks=[mask])
        for freq in (1, 18, 41):
            self.assertEqual(peak(3+np.sin(2*np.pi*freq*np.arange(4000)/1000)), freq)

    def test_steering_history(self):
        from dagger_coverage import observations, steering
        case = dict(id="test", spec=CASE)
        x = np.zeros((3200, INPUTS+4), "f")
        # Steering error is only present before the eligible label window.
        x[:200, HISTORY-CHANNELS+6] = -.25
        f = dict(t=np.arange(len(x))*5000, previous=np.zeros((len(x), 4)),
                 limited=np.tile([-.2, .2, 0., 0.], (len(x), 1)), yaw=np.zeros((len(x), 3)),
                 recovery=np.zeros((len(x), 5)), yaw_integral=np.full(len(x), .15),
                 course_blend=np.zeros(len(x)))
        good = np.arange(len(x)) > 3000
        row = steering(case, 1, observations(x, f), f, good, x)
        self.assertEqual(row["selected"], 199)
        self.assertEqual(row["history_overlap"], 199)
        self.assertEqual(row["history_aligned"], 199)
        self.assertEqual(row["ema_aligned"], 0)
        f["limited"] *= -1
        reverse = steering(case, 1, observations(x, f), f, good, x)
        self.assertEqual(reverse["history_aligned"], 0)

    def test_dagger_training_rows(self):
        from dagger import bands, scenarios, training_rows
        from train_dagger import WEIGHTS
        self.assertEqual(len(scenarios()), 192)
        f = dict(t=np.arange(6)*5000, previous=np.zeros((6, 4)), limited=np.tile([2, -4, 1, -3], (6, 1)),
                 status=np.array([2, 2, 2, 1, 2, 2]), submitted=np.ones(6), blend=np.ones(6),
                 guarded=np.zeros(6), limited_mode=np.zeros(6), degraded=np.zeros(6), recovery=np.zeros((6, 5)))
        f["recovery"][2, 0] = 1
        f["limited_mode"][4] = 1
        state = np.zeros((6, INPUTS+4), "f")
        state[:, -4:] = 1  # Distinguish the student action from all four labels.
        state[:, 0] = np.arange(6)
        row = dict(end="rim", duration_s=.03, decisions=6, valid=True)
        data, tail, counts = training_rows(state, f, row)
        np.testing.assert_array_equal(data[:, 0], [0, 1, 2, 5])
        np.testing.assert_array_equal(data[:, -4:], np.tile([.25, -.5, .25, -.75], (4, 1)))
        self.assertEqual(counts["recovery"], 1)
        self.assertEqual(counts["last200"], 4)
        self.assertFalse(tail.any())
        t = np.array([0, 5000, 505000, 805000])
        cut = bands(t, dict(row, duration_s=1.005))
        np.testing.assert_array_equal(np.array(WEIGHTS["taper"])[cut], [1, .75, .5, .25])
        np.testing.assert_array_equal(bands(t, dict(row, end="time")), [3]*4)
        for extra in (dict(handover_ms=0), dict(teacher_replay=True), dict(valid=False)):
            with self.assertRaises(ValueError):
                training_rows(state, f, dict(row, **extra))

    def test_second_round_sources(self):
        from bc_eval import weights
        from dagger import SEEDS, scenarios, source_model
        from shadow import collect
        roads, stand = scenarios("dagger2"), scenarios("stand2")
        self.assertEqual((len(roads), len(stand)), (192, 24))
        self.assertEqual(len({c["spec"]["seed"] for c in roads+stand+scenarios()}), 408)
        for seed in SEEDS:
            w = weights(source_model(seed, "stand2"))["weights"]
            self.assertEqual(source_model(seed, "stand2"), source_model(seed, "dagger2"))
            b = collect(stand[:1], w, 1, stand=True, record=False)
            self.assertFalse(b.states[:, :, HISTORY-CHANNELS+34:HISTORY-CHANNELS+36].any())
            self.assertNotIn("handover_ms", b.rows[0])

    def test_quiet_weights(self):
        from dagger_second import phases, restore
        x = np.zeros((8, INPUTS), "f")
        f = dict(t=np.array([999, 1000, 1999, 2000, 15000, 15001, 15999, 16000])*1000,
                 limited=np.zeros((8, 4)))
        x[2, HISTORY-CHANNELS+3] = .2
        f["limited"][5, 0] = -.05
        np.testing.assert_array_equal(phases(x, f), [0, 1, 0, 0, 2, 0, 2, 0])
        groups = np.array([0, 1, 2, 0, 0, 0])
        w = restore(groups, np.array([1., 1., 1., .25, .5, .75]), 3)
        np.testing.assert_allclose(np.bincount(groups, weights=w), [1.5]*3)
        self.assertAlmostEqual(w[3]/w[0], .25)

    def test_accumulated_heading(self):
        x = np.zeros((601, INPUTS), "f")
        x[:300, HISTORY-CHANNELS+6] = 2
        x[300:, HISTORY-CHANNELS+6] = -2
        y = native.student_heading(x, 200, True)
        np.testing.assert_allclose(y[[0, 1, 100, 300, 500, 600]], [0, .024, 2.4, 4, 2.4, 0], atol=1e-6)
        np.testing.assert_array_equal(native.student_heading(-x, 200, True), -y)
        model = Student(accumulate=True)
        with torch.no_grad():
            model.net[0].weight[:, -1].normal_(std=.08)
        w = model.export()
        rows, batch, _ = sample([CASE, dict(CASE, half=True)], w, 200, jobs=2)
        for r, data in zip(rows, batch, strict=True):
            obs = data[:r["decisions"], :-4].copy()
            np.testing.assert_array_equal(obs[:, INPUTS], native.student_heading(obs[:, :INPUTS].copy(), 200, True))
            action = native.student_infer(w, obs)
            np.testing.assert_array_equal(action, data[:len(obs), -4:])
            np.testing.assert_allclose(action, model(torch.from_numpy(obs)).detach().numpy(), atol=2e-5, rtol=0)
        w[-1] = 0
        with self.assertRaises(RuntimeError):
            native.student_infer(w, x)

    def test_bounded_heading(self):
        for hz in (200, 250, 500):
            x = np.zeros((10*hz+1, INPUTS), "f")
            x[:5*hz, HISTORY-CHANNELS+6] = 1
            x[5*hz:, HISTORY-CHANNELS+6] = -1
            y = native.student_heading(x, hz, bounded=True)
            np.testing.assert_array_equal(native.student_heading(-x, hz, bounded=True), -y)
            self.assertEqual(y[5*hz], 4)
            self.assertAlmostEqual(y[5*hz+1], 4-2.4/hz, places=6)
            self.assertEqual(y[-1], -4)
            self.assertEqual(native.student_heading(x, hz, True)[5*hz+1], 4)
        w = Student(bounded=True).export()
        self.assertEqual(w[-1], 2)
        rows, batch, _ = sample([CASE], w, 200)
        obs = batch[0, :rows[0]["decisions"], :-4]
        self.assertGreater(len(obs), 0)
        x = obs[:, :INPUTS].copy()
        np.testing.assert_array_equal(obs[:, INPUTS], native.student_heading(x, 200, bounded=True))
        w[-1] = 3
        with self.assertRaises(RuntimeError):
            native.student_infer(w, obs.copy())

    def test_repeated_turns(self):
        import json
        from bc_eval import weights
        from e0 import ROOT, load_plan
        from check_heading import bounded_copy
        from tempfile import TemporaryDirectory
        from pathlib import Path

        case = next(c["spec"] for c in load_plan() if c["spec"].get("maneuver") == "slalom")
        with TemporaryDirectory() as folder:
            dest = Path(folder)/"bounded.npz"
            bounded_copy(ROOT/"reference/rl-e25f/noise-1249001.npz", dest)
            p = weights(dest)
        expected = sample([case], **p)[0][0]
        raw = native.student_turns(str(ROOT), json.dumps([case]), p["weights"], False)
        report = json.loads(raw)[0]
        first = report["rows"][0]
        self.assertEqual(first["end"], "running")
        for key in ("ball_rms_mm", "ball_peak_mm", "speed_mae", "yaw_mae", "stop_mae"):
            self.assertEqual(first[key], expected[key])
        second = report["rows"][1]
        self.assertLess(second["exit_s"], second["first_clip_s"])
        self.assertLess(report["tail"][0][0], second["exit_s"])
        with self.assertRaises(RuntimeError):
            native.student_turns(str(ROOT), json.dumps([CASE]), p["weights"], True)

    def test_torque_perturbations(self):
        from bc import TORQUE
        from torque_noise import TorqueNoise, VARIANTS, TAPS
        self.assertEqual(TAPS, tuple((20-4*j)//5 for j in range(FRAMES)))
        state = torch.random.get_rng_state()
        a, b, c = [TorqueNoise(mode, 13, "cpu") for mode in VARIANTS]
        u, v, both = a.draw(1024), b.draw(1024), c.draw(1024)
        self.assertTrue(torch.equal(torch.random.get_rng_state(), state))
        self.assertTrue(torch.equal(u[0], both[0]) and torch.equal(v[0], both[1]))
        self.assertFalse(torch.equal(c.draw(1024)[0], both[0]))
        self.assertAlmostEqual(float(u[0].std()), .03, delta=.001)
        self.assertEqual(c.waves[-1].tolist(), [1, -1, 1, -1, 1, 1])
        self.assertTrue(torch.equal(v[0][:, -4:], v[0][:, -8:-4]))
        x = torch.zeros(1024, INPUTS+1)
        shifted = c.shift(x, both[0])
        self.assertTrue(torch.equal(shifted[:, TORQUE], both[0]))
        self.assertFalse(x.any())
        shifted[:, TORQUE] = 0
        self.assertFalse(shifted.any())
        model = Student(accumulate=True)
        mu, loss = c.forward(model, x, both)
        self.assertTrue(torch.equal(mu, a.forward(model, x, u)[0]))
        self.assertTrue(torch.equal(loss, b.forward(model, x, v)[1]))
        self.assertGreater(loss.item(), 0)
        loss.backward()
        self.assertTrue(torch.isfinite(model.net[0].weight.grad).all())
        with torch.no_grad():
            model.net[0].weight[:, TORQUE] = 0
        self.assertLess(c.forward(model, x, both)[1].item(), 1e-14)

    def test_vibration_diagnostics(self):
        from vibration import band_rms, history_jacobian, sweep
        a = np.zeros((6, 4, 4))
        a[:, 3, 3] = [.1, .2, .3, .4, -.5, -.6]
        response = sweep(a)
        self.assertAlmostEqual(response[0, 3, 3].real, -.1)
        self.assertAlmostEqual(response[100, 3, 3].real, -1.3)
        self.assertAlmostEqual(response[100, 3, 3].imag, 0)
        blank = history_jacobian(np.zeros(SIZE, "f"), np.zeros((2, INPUTS), "f"))
        self.assertFalse(blank.any())
        # A unit alternating sequence at 200 Hz has RMS 1 including the Nyquist bin.
        n = np.arange(800)
        signal = np.column_stack(((-1.)**n, np.cos(2*np.pi*79.5*n/200), np.ones(len(n))))
        np.testing.assert_allclose(band_rms(signal, 200), [1., np.sqrt(.5), 0.], atol=1e-6)

    def test_bad_settings(self):
        with self.assertRaises(RuntimeError):
            sample([CASE], self.weights, 300)
        with self.assertRaises(RuntimeError):
            sample([CASE], self.weights[:-1], 250)
        with self.assertRaises(ValueError):
            sample([CASE], np.full(SIZE, np.nan, "f"), 250)


if __name__ == "__main__":
    unittest.main()
