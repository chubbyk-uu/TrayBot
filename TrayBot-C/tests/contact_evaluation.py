"""核对离地事件配对、时间单位和盲测清单，不改动实际仿真。"""
import unittest

import numpy as np

from generalization import fingerprint, manifest, validation_v22
from wheel_contact import changes, jobs, pairs, varied_jobs


class ContactEvaluation(unittest.TestCase):
    def test_two_bounces_cannot_use_same_estimate(self):
        times = np.arange(0, 20000, 500)
        contact = np.ones(times.size, dtype=bool)
        contact[2:4] = False
        contact[7:25] = False
        events = changes(~contact)
        self.assertEqual(events.tolist(), [2, 4, 7, 25])
        hit, extra = pairs(events[::2], np.array([6, 38]), times)
        self.assertEqual(hit, {7: 6})
        self.assertEqual(extra, {38})

    def test_tolerance_measured_in_microseconds(self):
        for dt in (500, 1000):
            t = np.arange(0, 40000, dt)
            actual = np.array([8000 // dt, 24000 // dt])
            for sign in [-1, 1]:
                predicted = actual + sign * (6000 // dt)
                self.assertEqual(len(pairs(actual, predicted, t)[0]), 2)
                self.assertEqual(len(pairs(actual, predicted + sign, t)[0]), 0)
            self.assertEqual(pairs(actual, np.array([], dtype=int), t), ({}, set()))

    def test_blind_and_development_commands_are_frozen(self):
        values = [
            (validation_v22(20261221), 480,
             "7ec2c68495dfa718293ff3c166f1b5faf3ffa0dd952ba517b597db69d496aa73"),
            (validation_v22(), 480, "a0a7a12a76d0b498c765256ac18220e0a6f157d10feaa06f695b0434fb7d9578"),
            (manifest(True), 240, "d81673210f5120edee679db97ca301866eb0df39787818df435c5d6fa8ecf72f"),
            (manifest(), 544, "9097103b266d55965e058dd370890e0eda8185030f46882b22ecf99738210b3d"),
            (dict(jobs()), 216, "5056b352c3274e3f7ee32510962aa9733c466a4a623a07c2070323fa8495d3b1"),
            (dict(varied_jobs()), 96, "bb350365ab8a63ed335007bc30f3d770b30ae7e9015445d807715b1904704d4d"),
        ]
        all_commands = set()
        for group, length, digest in values:
            self.assertEqual(len(group), length)
            self.assertEqual(fingerprint(group), digest)
            unique = set(map(tuple, group.values()))
            self.assertEqual(len(unique), length)
            self.assertTrue(all_commands.isdisjoint(unique))
            all_commands.update(unique)


if __name__ == "__main__":
    unittest.main()
