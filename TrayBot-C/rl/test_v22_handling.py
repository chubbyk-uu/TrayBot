import unittest

import numpy as np

from drive_reversals import changes
from drive_suite import inputs
from v22_handling import WIDTHS, compare, inner, pulses, summaries, timing


def trial(side=1, size=400):
    fields = ("v raw_v raw_w ref_w shape_w target_w demand_w yaw x y bx by nl nr "
              "limited qp_status qp_delta_w yaw_accel")
    x = {k: np.zeros(size) for k in fields.split()}
    x["v"][:] = .8
    for key, k in zip("raw_w ref_w shape_w target_w demand_w yaw".split(),
                      [50, 55, 60, 65, 70, 75]):
        x[key][:k] = -.25*side
        x[key][k:] = .25*side
    x["raw_w"][125:] = 0.
    return x


class HandlingTest(unittest.TestCase):
    def test_inputs(self):
        plans = list(pulses())
        self.assertEqual(len(plans), 12*len(WIDTHS))
        self.assertEqual(len({s["id"] for s in plans}), len(plans))
        for l, r in zip(plans[::2], plans[1::2]):
            a, b = inputs(l)[0], inputs(r)[0]
            np.testing.assert_array_equal(a*[1, -1], b)
            self.assertIn(10*np.count_nonzero(a[:, 1] < 0.), WIDTHS)
            self.assertEqual(l["seed"], r["seed"])

    def test_physics_time(self):
        for half in (False, True):
            step = 4 if half else 2
            d = dict(v=np.arange(3*step+1))
            a = dict(t_us=np.arange(4)*2000)
            x = inner(d, a, half)
            np.testing.assert_array_equal(x["v"], np.arange(1, 4)*step-1)
            np.testing.assert_array_equal(x["t_us"], [0, 2000, 4000])
            with self.assertRaises(ValueError):
                inner(d, dict(t_us=a["t_us"]+2000), half)

    def test_signed_stages(self):
        for sign in (-1, 1):
            x = trial(sign)
            item, = changes(x, False)
            self.assertEqual((item["at_ms"], item["window_ms"]), (100, 150))
            r = compare(item, x, x, False)
            self.assertEqual((r["shape_target"], r["target_demand"], r["demand_car"]), (10, 10, 12))
            self.assertEqual(r["yaw_ms"], 52)
            self.assertEqual((r["eligible"], r["matched"], r["car_change"]), (1, 1, 0))
            self.assertAlmostEqual(r["release_rad"], .125)
            self.assertEqual(r["release_old_rad"], 0.)
            x["raw_w"][126] = -sign
            self.assertNotIn("release_rad", timing(x, item, False))

    def test_miss_and_censor(self):
        x = trial()
        item, = changes(x, False)
        short = compare(item, x, trial(size=99), False)
        self.assertEqual((short["yaw_ms"], short["censored"], short["lost"]), ("", 1, 1))
        ended = compare(item, x, trial(size=20), False)
        self.assertEqual((ended["eligible"], ended["lost"]), (0, 1))
        shifted = trial()
        shifted["yaw"][:] = .25
        other = compare(item, x, shifted, False)
        self.assertEqual((other["eligible"], other["matched"], other["car_change"]), (0, 0, ""))

    def test_input_weight(self):
        x = trial()
        item, = changes(x, False)
        tag = dict(mask=0, dt=1., sport=0, group="motion", width=0, at_ms=100)
        ok = dict(tag, sha256="a", **compare(item, x, x, False))
        miss = dict(tag, sha256="b", **compare(item, x, trial(size=20), False))
        inputs_, (summary,) = summaries([ok, ok, ok, miss])
        self.assertEqual(len(inputs_), 2)
        self.assertEqual((summary["roads"], summary["inputs"], summary["yaw_rate"]), (4, 2, .5))


if __name__ == "__main__":
    unittest.main()
