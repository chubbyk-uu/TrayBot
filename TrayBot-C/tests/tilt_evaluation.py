"""回放前缀、诊断集和越界时间单位。"""
import hashlib
import tempfile
import unittest
from pathlib import Path

from tilt_study import check_prefix, measure, trials


class TiltEvaluation(unittest.TestCase):
    def test_wheel_time_by_contact_and_torque(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "clip.csv"
            path.write_text("end_us,lean,pitch,roll,ball_x,ball_y,wheel_touch_L,wheel_touch_R,"
                            "req_L,req_R,req_P,req_T,lim_L,lim_R,lim_P,lim_T\n"
                            "500,.5,0,0,0,0,1,0,7,-7,0,0,6,-6,0,0\n"
                            "1000,.7,0,0,0,0,1,1,5,-7,0,0,3,-6,0,0\n")
            r = measure(path, 2, 2, wheel_limit=6.)
            self.assertEqual(r["clip_air_wheel_ms"], .5)
            self.assertEqual(r["clip_derated_wheel_ms"], .5)
            self.assertEqual(r["clip_rated_wheel_ms"], 1.)

    def test_original_cases(self):
        selected = list(trials())
        self.assertEqual(len(selected), 104)
        self.assertEqual(len({s[1] for s in selected}), len(selected))
        self.assertTrue(all(s[2][3] == "mpc21" for s in selected))

    def test_replay_prefix_includes_triggering_frame(self):
        data = b"TBV1REP1" + b"ab" + b"cd" + b"ef"
        digest = hashlib.sha256(data[:-2]).hexdigest()
        check_prefix(data, 3, 2, digest)
        check_prefix(data[:-2] + b"XY", 3, 2, digest)
        for altered in (data[:-3] + b"Xef", data[:-1]):
            with self.assertRaises(ValueError):
                check_prefix(altered, 3, 2, digest)

    def test_duration_and_return(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "test.csv"
            for dt in [500, 1000]:
                torque = ",".join(f"{q}_{a}" for q in ("req", "lim") for a in "LRPT")
                path.write_text("end_us,lean,pitch,roll,ball_x,ball_y,wheel_touch_L,wheel_touch_R,"
                                + torque + "\n" + "".join(
                    f"{i*dt},{angle},0,0,0.03,0.04,1,0,{i},1,0,0,1,1,0,0\n"
                    for i, angle in enumerate([.5, .63, .81, .5], 1)))
                result = measure(path, 4, 2)
                self.assertEqual(result["wheel_clip_ms"], dt / 1000)
                self.assertEqual(result["both_wheels_clip_ms"], 0.)
                self.assertEqual(result["one_contact_ms"], 2 * dt / 1000)
                self.assertEqual(result["return_35_ms"], 2 * dt / 1000)
                self.assertEqual(result["over_45_ms"], dt / 1000)
                self.assertAlmostEqual(result["ball_at_35_mm"], 50.)
                with self.assertRaises(ValueError):
                    measure(path, 4, 3)


if __name__ == "__main__":
    unittest.main()
