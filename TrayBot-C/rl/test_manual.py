import unittest
import numpy as np
from e6 import read
from manual import bands, frozen, policies, commands, run, REF


class Manual(unittest.TestCase):
    def test_scan_outage(self):
        c = frozen()[1]
        a = policies()["dagger"]
        cmd = np.zeros((100, 2))
        _, x, _ = run(c, a, cmd=cmd, enhanced=True)
        _, base, _ = run(c, a, cmd=cmd, enhanced=True, diagnose=True)
        np.testing.assert_array_equal(x, base[:, :28])
        for half in (True, False):
            for mask in (1, 2, 3):
                _, y, s = run(c, a, half, cmd, enhanced=True, diagnose=True, blank=[300, 500, mask])
                self.assertTrue(y[300:345, 28:30].all())
                self.assertTrue(y[550:, 28:30].all())
                for j in range(2):
                    valid = not mask & (1 << j)
                    self.assertTrue((y[360:500, 28+j] == valid).all())
                    self.assertTrue((s[72:100, 244+j] == valid).all())

    def test_spectrum(self):
        t = np.arange(5000) * 0.001
        for freq, channel in [(1, 1), (15, 2), (80, 3), (120, 4)]:
            a = bands(np.sin(t[:, None] * freq * 2 * np.pi))
            self.assertEqual(np.argmax(a), channel)
            self.assertAlmostEqual(a[channel], 2**-0.5, places=3)

    def test_input(self):
        plan = frozen()
        self.assertEqual(len(plan), 24)
        for c in plan:
            u = commands(c)
            self.assertTrue(np.all(abs(u) <= ([1.9, 2] if c["sport"] else [1.2, 0.6])))
            self.assertFalse(np.any(u[-100:]))

    def test_teacher_profile(self):
        c = frozen()[1]
        a = policies()["dagger"]
        cmd = np.zeros((500, 2))
        cmd[100:] = [1.4, 1.4]
        _, x, s = run(c, a, cmd=cmd, enhanced=True, collect=True)
        _, y, t = run(c, a, cmd=cmd, enhanced=True, collect=True, match_profile=True)
        np.testing.assert_array_equal(x[:, :22], y[:, :22])
        np.testing.assert_array_equal(s[:, :285], t[:, :285])
        self.assertTrue(np.any(s[:, 285:289] != t[:, 285:289]))
        self.assertTrue(np.all(abs(t[:, 285:289]) <= [8, 8, 4, 4]))
        with self.assertRaisesRegex((RuntimeError, ValueError), "sport labels"):
            run(c, a, cmd=cmd, match_profile=True)

    def test_replay(self):
        c = frozen()[0]
        arms = policies()
        for label in ("dagger", "mpc21"):
            m, x, _ = run(c, arms[label])
            old = next(
                r for r in read(REF / "drive-dagger/results.tsv") if r["case"] == f"arena-{label}-1"
            )
            self.assertEqual(m["ball_peak_mm"], float(old["peak_mm"]))
            self.assertEqual(len(x), 60000)
            if label == "dagger":
                _, other, s = run(c, arms[label], collect=True)
                np.testing.assert_array_equal(x[:, :22], other[:, :22])
                self.assertEqual(s.shape, (12000, 290))
                self.assertTrue(np.isfinite(s).all())
            else:
                _, student, _ = run(c, arms["dagger"], mask=15, enhanced=True)
                np.testing.assert_array_equal(x[:, :8], student[:, :8])


if __name__ == "__main__":
    unittest.main()
