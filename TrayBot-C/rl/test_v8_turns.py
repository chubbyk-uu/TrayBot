import unittest

import numpy as np
from v8_turns import measure, validation
from v76pure_sample import FIELDS


class SlopeTurns(unittest.TestCase):
    def test_schedule(self):
        specs = validation(False)
        self.assertEqual([dict(s, half=True) for s in specs], validation(True))
        self.assertEqual(len({s["seed"] for s in specs}), 24)
        for grade in (2, 3, 4):
            lanes = [s for s in specs if s["station_order"][0] == grade]
            self.assertEqual(len(lanes), 8)
            self.assertEqual(sum(s["knots"][2][2] > 0 for s in lanes), 4)
        for s in specs:
            self.assertEqual(sorted(s["station_order"]), list(range(1, 6)))
            self.assertEqual(s["source"], "command")
            ts = [k[0] for k in s["knots"]]
            self.assertEqual(ts, sorted(set(ts)))
            for t, v, w in s["knots"]:
                self.assertTrue(t % 10 == 0 and 0 <= t < s["seconds"] * 1000)
                self.assertTrue(abs(v) <= 1.2 and abs(w) <= 0.6)

    def test_failure_does_not_borrow_a_later_finish(self):
        rows = np.zeros((3, len(FIELDS)))
        for name, values in (
            ("dt", [0.02, 0.01, 0.02]),
            ("end", [0, 4, 1]),
            ("ball_peak", [0.1, 0.18, 0.23]),
            ("ev", [0, 0.3, 1.0]),
        ):
            rows[:, FIELDS.index(name)] = values
        r = measure(validation(False)[0], rows)
        self.assertEqual(r["end"], "rim")
        self.assertEqual(r["seconds"], 0.03)
        self.assertEqual(r["peak_mm"], 180)
        self.assertAlmostEqual(r["speed_mae"], 0.1)
