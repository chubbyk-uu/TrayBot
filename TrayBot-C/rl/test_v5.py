import unittest
import numpy as np
from v5 import rollout, hard, CAPS


class TestHigh(unittest.TestCase):
    def test_transport(self):
        a = hard()[0]
        b = dict(a, spec=dict(a["spec"], mm=12))
        base = rollout([a, b], record=True)
        z = rollout([a, b], "active", record=True)
        self.assertEqual(base.rows, z.rows)
        self.assertTrue(np.array_equal(base.trace[:, :, :84], z.trace[:, :, :84]))
        # Changing a future obstacle cannot affect the policy before reaching it.
        self.assertTrue(np.array_equal(z.data[0, :500, :48], z.data[1, :500, :48]))
        self.assertFalse(np.array_equal(z.data[0, :500, 48:88], z.data[1, :500, 48:88]))
        pulse = dict(a, spec=dict(a["spec"], test_bias=(CAPS * 2).tolist()))
        for hz in (25, 50, 100):
            x = rollout([pulse], "pulse", hz, record=True).frames(0)
            self.assertTrue(np.allclose(x[5200, 25:28], CAPS))
            self.assertTrue(np.all(abs(np.diff(x[:, 25:28], axis=0)) <= CAPS * 0.1 + 1e-12))
            self.assertTrue(np.array_equal(x[:5000, :84], base.frames(0)[:5000, :84]))
            self.assertTrue((np.abs(x[:, 5:9]) <= [8.0, 8.0, 4.0, 4.0]).all())
            self.assertTrue((x[:, 15:17] == base.frames(0)[:, 15:17]).all())
            self.assertTrue(np.allclose(x[5500:, 25:28], 0))


if __name__ == "__main__":
    unittest.main()
