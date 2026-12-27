import unittest
import numpy as np

from drive_coverage import policies
from drive_course import DEV, limits
from drive_motion import LANES, MOVES, training_bank
from drive_suite import development, inputs, sample, trace
from v76pure_sample import Sampler, metrics, EMPTY


class DriveSuiteTest(unittest.TestCase):
    def test_manual_clock(self):
        t = np.array([[13000, .8, -.1], [20000, -.2, 0], [20000, 1, .3], [30001, 0, 0]])
        np.testing.assert_array_equal(sample(t, 40001), [[0, 0], [0, 0], [1, .3], [1, .3], [0, 0]])

    def test_motion_banks(self):
        seen, seeds = set(), set()
        for b in range(10):
            group = training_bank(b, fixed=False)
            self.assertEqual(len(group), 48)
            for s in group:
                self.assertNotIn(s["seed"], seeds)
                seeds.add(s["seed"])
                self.assertLess(s["seed"], DEV)
                k = np.array(s["knots"])
                self.assertTrue(np.all(np.diff(k[:, 0]) > 0))
                self.assertLess(k[-1, 0], s["seconds"]*1000)
                self.assertTrue(np.all(abs(k[:, 1:]) <= limits(s["sport"])))
                if s["group"] == "motion":
                    seen.add((s["lane"], s["task"], s["sport"], s["side"]))
        self.assertEqual(len(seen), len(LANES)*len(MOVES)*4)

    def test_pairs(self):
        lookup = {}
        ids = set()
        for s in development():
            self.assertNotIn(s["id"], ids)
            ids.add(s["id"])
            if "record" not in s:
                self.assertGreaterEqual(s["seed"], DEV)
            if s["group"] in ("slope", "flat", "cross") or (
                s["group"] == "motion" and s["lane"] not in ("center", "return")
            ) or s["group"] == "roll":
                k = inputs(s)[0]
                np.testing.assert_array_equal(k, lookup.setdefault(s["seed"], k))

    def test_sampler_replay(self):
        drive, tray = policies()["sac"]
        for b, pos in ((1, 8), (3, 10)):
            for fixed in (False, True):
                s = training_bank(b, fixed=fixed)[pos]
                for half in (False, True):
                    m = metrics(Sampler([dict(s, half=half)]).collect(
                        drive, EMPTY if fixed else tray, count=350))
                    _, d = trace(s, half, fixed, (drive, tray))
                    n = 20*(1+half)
                    count = min(len(d["v"])//n, 350)
                    self.assertGreater(count, 120)
                    for key in ("v", "yaw", "x", "y", "pitch", "roll"):
                        np.testing.assert_array_equal(d[key][n-1:count*n:n].astype("f"), m[key][0, :count])
                    for key in ("raw_v", "raw_w", "ref_v", "ref_w"):
                        np.testing.assert_array_equal(d[key][:count*n:n].astype("f"), m[key][0, :count])

    def test_mpc_legacy_record(self):
        s = next(s for s in development() if s["id"] == "record/sport1")
        end, d = trace(s, False, False)
        self.assertEqual(end, "rim")
        self.assertEqual(len(d["v"]), 53514)
        self.assertAlmostEqual(1000*np.hypot(d["bx"], d["by"]).max(), 180.735, places=4)

    def test_read_only_audit(self):
        from drive_mechanisms import gates, world
        s = next(s for s in development()
                 if s["id"] == "roll/alternate_step/1--1-10-0.38-straight-+1")
        for agent in (None, *policies().values()):
            for half in (False, True):
                end, old = trace(s, half, False, agent)
                now, d, a = trace(s, half, False, agent, audit=True)
                self.assertEqual(end, now)
                for k in old:
                    self.assertEqual(d[k].tobytes(), old[k].tobytes(), k)
                step = 4 if half else 2
                np.testing.assert_array_equal(a["t_us"], np.arange(0, len(d["v"]), step)*(2000//step))
                self.assertTrue(np.all(a["ir_age"][a["ir_ok"] > 0] >= 0))
                wp, wr = world(d["roll"], d["pitch"], d["gp"], d["gr"])
                np.testing.assert_allclose(wp, d["wp"], atol=1e-8)
                np.testing.assert_allclose(wr, d["wr"], atol=1e-8)
                if agent is None:
                    trigger = gates({**a, "demand_w": d["demand_w"][::step]})["trigger"]
                    ts = np.flatnonzero(trigger)
                    self.assertTrue(len(ts))
                    self.assertEqual(a["wheel_fast"][ts[0]], 0)
                    self.assertEqual(a["wheel_fast"][ts[0]+1], 1)
                    hold = np.convolve(trigger, np.ones(150, int))[:len(trigger)] > 0
                    np.testing.assert_array_equal(hold, a["fast"])
                else:
                    left = a["wheel_l"][::10] - a["enc_l"][::10]
                    right = a["wheel_r"][::10] - a["enc_r"][::10]
                    np.testing.assert_allclose(a["feed_c"][::10], (left+right)/24)
                    np.testing.assert_allclose(a["feed_d"][::10], (right-left)/24)
                    self.assertLessEqual(abs(a["world_r"]).max(), .48)
                    self.assertGreater(abs(a["world_r"]).max(), .002)
                    self.assertEqual(a["parked"][0], 0)

    def test_audit_alignment(self):
        from drive_mechanisms import first, forecast
        self.assertEqual(first([False, True, False, True, True, True], count=3), 3)
        self.assertIsNone(first([False, True, False], count=2))
        # A 10 ms old prediction arrives at tick 5, physical outputs are interval ends.
        a = np.arange(220)
        d = {"qp_status": 2*(a == 5), "qp_sample": a*0}
        for k in ("x", "y"):
            d["b"+k] = a
            d["qp_near_"+k] = a-1
            d["qp_far_"+k] = a+194
        self.assertEqual(forecast(d, 0, 199)["far_n"], 0)
        f = forecast(d, 0, 200)
        self.assertEqual((f["near_n"], f["far_n"], f["near_x_mm"], f["far_y_mm"]), (1, 1, 0, 0))

    def test_support_and_velocity_windows(self):
        from drive_windows import markers, windows, velocity
        n = 510
        d = {k: np.zeros(n) for k in (
            "hl hr nl nr xl xr x y v yaw raw_w bx by roll wr sat_roll plan_rate_r fast "
            "tray_fy tau_roll tau_p").split()}
        d["nl"][:] = d["nr"][:] = 1
        d["nl"][30:34] = d["nl"][50:55] = 0
        d["xl"][:] = d["xr"][:] = np.arange(n)/10
        d["hl"][20:22] = .015
        d["hr"][23:30] = .015
        d["by"] = np.arange(n)*.002
        s = dict(group="roll", start=2., length=1., cycles=2)
        hit = list(markers(s,d))
        self.assertIn(("pass1",20),hit)
        self.assertIn(("pass2",25),hit)
        self.assertIn(("exit",30),hit)
        self.assertIn(("switch",23),hit)
        self.assertIn(("landL",55),hit)
        self.assertNotIn(("landL",34),hit)
        np.testing.assert_allclose(velocity(d["by"])[10:], 1.)
        w = next(r for r in windows(s,d) if r["event"] == "exit")
        self.assertEqual((w["early_ms"], w["late_ms"]), (200,758))
        self.assertAlmostEqual(w["early_peak"],260.)

    def test_pre_peak_alarms(self):
        from drive_phases import alarms
        d = {k: np.zeros(501) for k in ("bx by est_vy meas_by ir_ok fast lateral gx "
                                        "est_v est_w demand_w bank").split()}
        d["by"][100:150] = .12
        d["by"][400:] = -.11
        d["ir_ok"][300:] = 1
        d["meas_by"][290] = -.15
        d["meas_by"][300] = .11
        d["est_vy"][350] = -.8
        d["fast"][310:315] = 1
        a = alarms(d,1.)
        self.assertEqual((a["cross_ms"],a["first_projection_ms"],a["fast_seen_ms"]),
                         (802,102,182))
        self.assertEqual(alarms(d,.6)["cross_ms"],"")

    def test_axle_heading(self):
        from drive_phases import heading
        yaw = np.linspace(-np.pi,np.pi,19)
        pitch, roll = .32, -.28
        x, y = np.sin(pitch)*np.sin(roll), np.cos(roll)
        dx = x*np.cos(yaw)-y*np.sin(yaw)
        dy = x*np.sin(yaw)+y*np.cos(yaw)
        h = heading(dx,dy,pitch,roll)
        np.testing.assert_allclose(np.exp(1j*h),np.exp(1j*yaw),atol=1e-12)

    def test_reversal_must_persist_before_release(self):
        from drive_reversals import changes
        d = {k:np.ones(500) for k in ("v raw_v raw_w ref_w shape_w demand_w yaw").split()}
        d["limited"] = np.zeros(500)
        d["raw_w"][100:300] = -1
        d["raw_w"][300:] = 0
        d["ref_w"][125:] = -1
        d["shape_w"][150:] = -1
        d["demand_w"][155:] = -1
        d["yaw"][280:] = -1
        r, = changes(d,True)
        self.assertEqual((r["ref_w_ms"],r["shape_w_ms"],r["demand_w_ms"],r["yaw_ms"]),
                         (50,100,110,""))
        d["yaw"][175:] = -1
        r, = changes(d,True)
        self.assertEqual(r["yaw_ms"],152)
