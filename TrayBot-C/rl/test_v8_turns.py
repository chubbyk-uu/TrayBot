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


class TurnTune(unittest.TestCase):
    def test_training_disjoint_and_keeps_high_speed(self):
        from v8_turn_train import BUDGET, START, course

        seeds = {s["seed"] for s in validation(False)}
        for bank in range(START // 50, (START + BUDGET) // 50):
            specs = course(bank)
            self.assertEqual(len(specs), 48)
            self.assertEqual(len({s["seed"] for s in specs}), 48)
            self.assertTrue(seeds.isdisjoint(s["seed"] for s in specs))
            seeds.update(s["seed"] for s in specs)
            ramps = [s for s in specs if s["kind"] == "arena" and s["task"] == "turn"]
            self.assertEqual(len(ramps), 10)
            self.assertEqual(sum(s["knots"][2][2] > 0 for s in ramps), 5)
            for task in ("brake", "turn", "slalom"):
                self.assertTrue(any(s["task"] == task and s["speed"] >= 2.95 for s in specs))
            for group in ("manual", "edge", "terrain", "park"):
                self.assertTrue(any(s["group"] == group for s in specs))

    def test_stationary_network_cannot_change(self):
        from v8_turn_train import REFERENCE, Moving
        from v76pure_sample import TRAY

        net = Moving(device="cpu", graph=False)
        w = np.load(REFERENCE)
        d = net.actor.drive.export()
        net.freeze(w)
        np.testing.assert_array_equal(net.actor.park.export(), w[TRAY:])
        np.testing.assert_array_equal(net.actor.drive.export(), d)
        self.assertFalse(any(p.requires_grad for p in net.actor.park.parameters()))
        self.assertTrue(all(p.requires_grad for p in net.actor.drive.parameters()))

    def test_ranking_never_trades_an_old_finish_for_a_gain(self):
        from v8_turn_eval import delta, ranking

        ref = [{"seed": i, "end": "time" if i < 12 else "rim", "peak_mm": 90.0} for i in range(24)]
        new = [dict(r, end="time" if 1 <= r["seed"] < 16 else "rim") for r in ref]
        r = delta(new, ref)
        self.assertEqual((r["gained"], r["lost"]), (4, 1))
        unchanged = dict(end="time", peak=110.0, **delta(ref, ref))
        regressed = dict(end="time", peak=60.0, **r)
        self.assertGreater(ranking([unchanged] * 2), ranking([regressed] * 2))
        with self.assertRaises(ValueError):
            delta(new[:-1], ref)

    def test_shift_no_wrap_no_throttle_change(self):
        from v8_pad_timing import shifted

        x = np.zeros((20, 2))
        x[:, 0] = np.arange(len(x))
        x[7:11, 1] = 0.51
        for k in (-3, 5):
            y = shifted(x, k * 10)
            np.testing.assert_array_equal(y[:, 0], x[:, 0])
            np.testing.assert_array_equal(y[7 + k : 11 + k, 1], x[7:11, 1])
            self.assertEqual(np.count_nonzero(y[:, 1]), 4)
        with self.assertRaises(ValueError):
            shifted(x, 11)
