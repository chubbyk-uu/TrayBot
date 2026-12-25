"""1b-R 动作前噪声、复位摩擦、课程与解冻边界。"""
import unittest
from collections import Counter

import numpy as np
from test_v76pure import plane
from v76pure_course import QUOTA, plan
from v76pure_sample import Sampler, inputs, metrics
from v76pure_train import road_lr


class RoadRevision(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.w = np.load("reference/rl-v76/pure/flat/ema.npy")

    def test_before_action(self):
        specs = [plane(seconds=8, knots=[[0,0,0],[500,1.2,0],[3400,0,0],[7000,0,.5]])]
        z = np.random.default_rng(131).standard_normal((1,850,4), dtype="f")
        z[..., 2:] = 0
        rows, f, sigma = Sampler(specs).adaptive(self.w,z,[.045,.065])
        m = metrics(rows)
        self.assertEqual(f[0,0,0], .125)
        self.assertEqual(f[0,25,0], 1)
        self.assertEqual(f[0,170,0], 1)
        self.assertEqual(f[0,350,0], 1)
        self.assertEqual(f[0,400,0], .125)
        self.assertEqual(m["episode"][0,400], 1)
        self.assertTrue(np.any((f[...,0]<1)&(f[...,0]>.125)))
        self.assertTrue(np.all(sigma[...,:2]>=.010))
        np.testing.assert_array_equal(rows, Sampler(specs).collect(self.w, noise=z*sigma))
        z[:,25:] *= -1
        _, g, _ = Sampler(specs).adaptive(self.w,z,[.045,.065])
        np.testing.assert_array_equal(f[:,:26],g[:,:26])

    def test_reset_friction(self):
        for terrain in ({}, dict(kind="rough",start=1.,length=4.,mm=5)):
            spec = plane(speed=1.2,seconds=.6,challenge={"wheel_mu":.1},**terrain)
            pool = Sampler([dict(spec,friction=[.1,.3,.45])])
            rows = pool.collect(self.w,count=90)
            for i,mu in enumerate((.1,.3,.45)):
                single = dict(spec, seed=spec["seed"]+(i<<32),challenge={"wheel_mu":mu})
                expected = Sampler([single]).collect(self.w,count=30)
                actual = rows[:,i*30:(i+1)*30]
                np.testing.assert_array_equal(inputs(actual)["state"],inputs(expected)["state"])
                for k in ("v","yaw","slip","end"):
                    np.testing.assert_array_equal(metrics(actual)[k],metrics(expected)[k])

    def test_schedule(self):
        self.assertEqual(road_lr(51,True),1e-5)
        self.assertEqual(road_lr(150,True),2e-4/3)
        self.assertEqual(road_lr(3250,True),2.5e-5/3)
        for start in range(15,65,5):
            specs = [s for bank in range(start,start+5) for s in plan("1b",bank,revised=True)]
            self.assertEqual(Counter(s["group"] for s in specs),QUOTA["road_r"])
            self.assertEqual(len({s["seed"] for s in specs}),240)
            self.assertEqual(len({(s["height"],s["mode"]) for s in specs
                if s["group"]=="script" and s["speed"]>=2.8}),10)
            self.assertEqual(sum("friction" in s for s in specs),10)
            self.assertEqual(sum(s["task"]=="slope_stop" and s["group"]=="single" for s in specs),8)
