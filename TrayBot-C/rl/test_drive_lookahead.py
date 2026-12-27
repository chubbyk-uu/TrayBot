import unittest

import numpy as np

from drive_lookahead import braking, errors, events, lookahead, match, phase, targets


class LookaheadTest(unittest.TestCase):
    def test_signed_event_and_rearm(self):
        y = np.array([0., .1, .11, .095, .12, .070, .101, -.105])
        for dt in (1., .5):
            self.assertEqual(list(events(y, dt)), [3*dt, 7*dt])
            self.assertEqual(list(events(-y, dt)), [8*dt])

    def test_alert_runs_and_censoring(self):
        y = np.zeros(450)
        y[[80, 130]] = .101
        mask = np.zeros(45, dtype=bool)
        mask[[1, 2, 3, 22, 23, 44]] = True
        rows = list(match(y, 1., mask, 1))
        self.assertEqual([r["status"] for r in rows], ["hit", "miss", "unmatched", "censored"])
        self.assertEqual(rows[0]["lead_ms"], 71)
        rows = list(match(y, 1., mask, 2))
        self.assertEqual(rows[0]["lead_ms"], 61)
        self.assertEqual(len(rows), 3)
        self.assertEqual(list(match(-y, 1., mask, 2))[0]["status"], "unmatched")

    def test_outer_boundary(self):
        for n in (10, 20):
            a = {k: np.zeros(5) for k in
                 "meas_by est_vy mpc_vy bank gx est_w est_pitch qp_status qp_sample qp_near_y ir_ok".split()}
            a["ir_ok"][1] = 1
            a["est_vy"][1] = .5
            a["qp_status"][2] = 2
            a["qp_sample"][2] = 10000
            a["by"] = np.zeros(5*n)
            a["by"][2*n-1] = .005
            r, = list(errors(a, n, {}))
            self.assertEqual((r["native"], r["restored"], r["phase"]), (5., 0., "ball"))
            a["qp_sample"][2] = 20000
            with self.assertRaises(ValueError):
                list(errors(a, n, dict(name="wrong clock")))

    def test_phase_and_decay(self):
        bank = np.array([-.04, -.01, .02, .04, .04])
        w = np.array([-.5, .4, .5, 0., .1])
        v = np.array([0., 0., 0., .21, 0.])
        self.assertEqual(list(phase(bank, w, v)), ["out", "return", "reverse", "ball", "quiet"])
        np.testing.assert_array_equal(phase(-bank, -w, -v), phase(bank, w, v))
        p = lookahead(0., .5, .1, .15)
        self.assertLess(p["relative"], p["decay"])
        self.assertLess(p["decay"], p["fused"])

    def test_opposing_lead(self):
        for sign in (-1., 1.):
            a = {k: np.zeros(1) for k in
                 "gx bank est_pitch est_w target_p demand_w desired_pitch profile_v axle_v lateral est_v spin".split()}
            a.update(gx=np.array([sign]), roll_impact=np.ones(1), fast=np.ones(1),
                     target_r=np.array([-sign*np.arctan(.25/9.81)]), ir_ok=np.ones(1),
                     meas_by=np.array([sign*.05]), est_vy=np.array([sign*.5]),
                     qp_status=np.array([2]), qp_blend=np.ones(1))
            wr, alt, lead, corr = targets(a)
            self.assertAlmostEqual(corr[0], -sign/9.81)
            self.assertAlmostEqual(alt[0], sign*np.arctan(1./9.81))
            result = braking(a, {}, wr, alt, lead, corr)
            self.assertEqual((result["weaken"], result["flip"], result["cap"]), (1, 1, 0))


if __name__ == "__main__":
    unittest.main()
