"""公开对照使用同一份输入，数值超限和提前终止都保留。"""
from collections import Counter
import itertools
import unittest

from course import METRICS, command, groups, summary
from course_cases import cases, fingerprint, TIERS
from course_compare import compare, paired
from run_paths import ROOT


class CourseEvaluation(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.plan = cases()
        cls.groups = groups(cls.plan)

    def test_manifest(self):
        self.assertEqual(fingerprint(self.plan),
                         "1dd11bf36057505e03e0ee8096f52cae55bc0afe298bca525479150efa56631d")
        self.assertEqual([len(self.groups[k]) for k in TIERS], [156, 156, 40])
        self.assertEqual(len({r["id"] for r in self.plan}), len(self.plan))
        commands = {tuple(command(r["spec"], "mpc21")) for r in self.plan}
        self.assertEqual(len(commands), len(self.plan))
        for tier in TIERS[:2]:
            counts = Counter(r["id"].split("/")[1] for r in self.groups[tier])
            self.assertEqual(len(counts), 13)
            self.assertEqual(set(counts.values()), {12})

    def test_obstacles_and_commands(self):
        for r in self.plan:
            s = r["spec"]
            k = s["kind"]
            cmd = command(s, "mpc21")
            for name in ("classical", "mpc"):
                variant = command(s, name)
                variant[3] = "mpc21"
                self.assertEqual(variant, cmd)
            if k in ("step", "groove", "pit", "wave", "rough", "route"):
                self.assertLessEqual(s["mm"], dict(step=30, groove=50, pit=50, wave=50,
                                                   rough=30, route=20)[k])
            if k in ("uphill", "downhill"):
                self.assertLessEqual(s["grade"], 25)
            if s["speed"] >= 2.5:
                self.assertTrue(k == "flat" or s["mm"] <= 10)
        for tier in TIERS:
            slopes = self.groups[tier+"/slope"]
            for road in slopes:
                s = road["spec"]
                opposite = "uphill" if s["kind"] == "downhill" else "downhill"
                self.assertIn(dict(s, kind=opposite), [r["spec"] for r in slopes])
            for kind in ("step", "groove", "pit"):
                spec = [r["spec"] for r in self.groups[tier+"/"+kind]]
                for case, side in itertools.product(spec, ("both", "left", "right")):
                    self.assertIn(dict(case, side=side), spec)

    def test_all_standard_routes_kept_once(self):
        found = [(s["grade"], s["mm"]) for r in self.plan for s in [r["spec"]]
                 if s["kind"] == "route" and s["speed"] == 1.2 and s["length"] == 6.]
        self.assertCountEqual(found, itertools.product((4, 8, 12, 16), (5, 10, 15, 20)))

    def test_no_survivorship_filter_on_passes(self):
        rows = [dict(end="time", issues="", ball_rms_mm=2, **{"pass": True}),
                dict(end="time", issues="speed_mae", ball_rms_mm=8, **{"pass": False}),
                dict(end="rim", issues="rim|missed", ball_rms_mm=60, **{"pass": False})]
        for r in rows:
            for key in METRICS:
                r.setdefault(key, None)
        result = summary(rows)
        self.assertEqual((result["count"], result["passed"], result["completed"]), (3, 1, 2))
        self.assertEqual(result["completed_mean"], {"ball_rms_mm": 5})
        self.assertEqual(result["terminal"], {"rim": 1})
        self.assertEqual(summary(rows[-1:])["completed_mean"], {})

    def test_paired_windows(self):
        def row(i, passed, end, rms):
            return dict.fromkeys(METRICS, None) | {"id": i, "pass": passed, "end": end, "ball_rms_mm": rms}

        a = [row(1, True, "time", 2), row(2, True, "time", 3), row(3, False, "rim", 40)]
        b = [row(1, True, "time", 1), row(2, False, "time", 5), row(3, True, "time", 6)]
        stats = paired(a, b)
        self.assertEqual((stats["gained"], stats["lost"]), ([3], [2]))
        self.assertEqual(stats["common_completed"]["ball_rms_mm"], [2.5, 3.])
        self.assertEqual(stats["common_passed"]["ball_rms_mm"], [2., 1.])
        with self.assertRaises(ValueError):
            paired(a, b[::-1])

    def test_frozen_gate(self):
        ref = ROOT/"reference/rl-v3d"
        base = ROOT/"reference/course-v1/mpc21.tsv"
        fixed = compare(base, ref/"fixed.tsv")["results"]
        gated = compare(base, ref/"gate.tsv")["results"]
        self.assertEqual([fixed[k]["passed"][1] for k in TIERS], [154, 132, 25])
        self.assertEqual([gated[k]["passed"][1] for k in TIERS], [154, 137, 26])
        self.assertFalse(any(gated[k]["lost"] for k in TIERS))
        self.assertCountEqual(gated["challenge"]["gained"],
                              ["challenge/step/08", "challenge/pit/05", "challenge/pit/09"])

    def test_frozen_inputs_and_scores(self):
        ref = ROOT/"reference/course-v1"
        for name in ("classical", "mpc", "B-0250"):
            result = compare(ref/"mpc21.tsv", ref/(name+".tsv"))["results"]
            for tier in TIERS:
                row = result[tier]
                self.assertEqual(row["count"], len(self.groups[tier]))
                self.assertEqual(row["passed"][1]-row["passed"][0], len(row["gained"])-len(row["lost"]))
