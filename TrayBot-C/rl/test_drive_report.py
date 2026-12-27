import unittest
from collections import Counter
import numpy as np

import drive_cross
from drive_stats import passages
from drive_support import turns
from drive_detail import terrain, series, latency
from drive_match import actions
from drive_matrix import family
from drive_motion import training_bank
from drive_run import cases
from drive_suite import WEIGHTS, manifest, handling, inputs
from v8_archive import read


class DriveReportTest(unittest.TestCase):
    def test_freeze_and_families(self):
        suite = cases()
        self.assertEqual(manifest(), (WEIGHTS/"plan.jsonl.gz").read_bytes())
        self.assertEqual(len(suite), 728)
        seen = Counter((family(s), s["sport"]) for b in range(11)
                       for s in training_bank(b, fixed=False))
        for s in suite:
            if "record" not in s:
                self.assertGreater(seen[family(s), s["sport"]], 0, s["id"])

    def test_exposure(self):
        matrix = read(WEIGHTS/"matrix.tsv")
        for row in matrix:
            g = row["family"]
            if int(row["dev"]) and g != "record-only" and not g.startswith("flat/"):
                self.assertGreater(int(row["touched"]), 0, g)
        timing = [r for r in read(WEIGHTS/"intent.tsv.gz") if r["bank"]=="10"]
        self.assertEqual(len(timing), 48)
        for row in timing:
            self.assertGreater(int(row["near_contact"]),0)
        for s in training_bank(10, fixed=False):
            self.assertEqual(s["knots"][-1][1:], [0,0])
            self.assertLess(s["knots"][-1][0], s["seconds"] * 1000)

    def test_switch_supplement(self):
        dev = drive_cross.development()
        self.assertEqual(len(dev),72)
        self.assertEqual(manifest(dev), (WEIGHTS/"switch.jsonl.gz").read_bytes())
        seen, seeds = set(), set()
        for b in range(4):
            group = training_bank(11+12*b, fixed=False)
            self.assertEqual(len(group), 48)
            for s in group:
                seen.add((s["task"],s["sport"]))
                self.assertNotIn(s["seed"],seeds)
                seeds.add(s["seed"])
                t = np.array(s["knots"])[:,0]
                self.assertTrue((np.diff(t)>0).all())
                self.assertLess(t[-1],s["seconds"]*1000)
        for s in dev:
            self.assertIn((s["task"],s["sport"]), seen)
            self.assertNotIn(s["seed"],seeds)
        np.testing.assert_array_equal(turns(np.array([-12,1,-3,11,0,14,-10]),10),[3,6])

    def test_analog_and_countersteer(self):
        a = np.zeros((300,2))
        a[:100,1] = np.linspace(-.3,.3,100)
        a[160:,1] = -.25
        self.assertEqual(actions(a, False)["reverse"].sum(), 1)
        self.assertTrue(actions(a, False)["active"][60])
        self.assertFalse(actions(a*.001, False)["active"].any())

    def test_latency_must_persist(self):
        a = inputs(dict(seconds=32, knots=handling(False)))[0].repeat(2, axis=0)
        a[200:235,0] = 0
        a[204:209,0] = 1.
        d = {k:a[:,0] for k in ("v","ref_v","demand_v")}
        d.update({k:a[:,1] for k in ("yaw","ref_w","demand_w")})
        self.assertEqual(latency(d)["car_1mps"], 180)

    def test_series_separates_rebound_and_flight(self):
        x = np.arange(60)/10
        z = np.zeros_like(x)
        load = np.ones_like(x)
        load[20:30] = 0
        d = dict(x=x, y=z, v=z, xl=x, xr=x, yl=z+.2, yr=z-.2, pitch=z, roll=z,
                 nl=load, nr=z+1, hl=z+.01, hr=z, bx=z, by=z.copy())
        d["by"][42] = -.11
        a = list(passages(d,dict(length=4,cycles=4,start=0),""))
        self.assertEqual([w["section"] for w in a],[1,2,3,4,"after"])
        self.assertEqual([w["contact_ms"] for w in a[:4]], [50,50,0,50])
        self.assertEqual(a[2]["one_air_ms"],50)
        self.assertEqual([w["peak_mm"] for w in a], [0,0,0,0,110])

    def test_airborne_pass_is_not_contact(self):
        x = np.arange(0,4,.1)
        z = np.zeros_like(x)
        h = np.repeat([.01,-.01,.01,-.01],10)
        a = np.ones_like(x)
        a[20:30] = 0
        d = dict(xl=x,xr=x,nl=a,nr=a,hl=h,hr=-h,by=z,raw_w=z,yaw=z,v=z,roll=z,rate_r=z)
        hit, delta, flips = terrain(d)
        self.assertFalse(hit[20:30].any())
        self.assertEqual(len(flips), 1)
        rows = series(dict(length=4,cycles=4,start=0),d,"",delta,z)
        self.assertEqual([r["feature"] for r in rows],[1,2,4])
