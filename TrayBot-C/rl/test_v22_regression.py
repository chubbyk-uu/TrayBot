import json
import tempfile
import unittest
from pathlib import Path

import numpy as np

import manual
from v22_regression import REFERENCE, SCRIPT, compare, load_baseline, plan, protocol, simulate
from v8_archive import read, save, seal


class RegressionTest(unittest.TestCase):
    def test_development_only(self):
        tasks = plan()
        self.assertEqual(len(tasks), 185)
        self.assertEqual([s["seed"] for g, _, s, _ in tasks if g == "road"],
                         list(range(160000000, 160000048)))
        scripts = {(str(h), name) for g, name, _, _ in tasks if g in SCRIPT for h in (False, True)}
        archive = read(REFERENCE)
        self.assertEqual(scripts, {(r["half"], r["id"]) for r in archive})
        self.assertEqual(sum(g == "restart" and cmd.shape == (12800, 2) for g, _, _, cmd in tasks), 6)

    def test_baseline_changes_are_rejected(self):
        cmd = np.zeros((100, 2))
        tasks = [("restart", "test", {"seed": 4}, cmd)]
        rows = [dict(mask=0, half=h, group="restart", id="test", seed=4) for h in (False, True)]
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/"protocol.json").write_text(json.dumps(protocol(tasks)))
            save(root/"scores.tsv.gz", rows)
            save(root/"summary.tsv", [dict(n=2)])
            seal(root)
            self.assertEqual(load_baseline(root, tasks, {}), rows)
            cmd[40, 0] = .1
            with self.assertRaisesRegex(ValueError, "工况不一致"):
                load_baseline(root, tasks, {})
            cmd[40, 0] = 0
            (root/"scores.tsv.gz").write_bytes(b"bad data")
            with self.assertRaisesRegex(ValueError, "校验失败"):
                load_baseline(root, tasks, {})

    def test_raw_stick_and_controller_clock(self):
        spec = dict(id="test", seed=3, sport=False, arena=False)
        cmd = np.zeros((100, 2))
        cmd[10:40] = (1.2, .6)
        cmd[40:80] = (-.8, -.5)
        for half in (False, True):
            base, trace, _ = manual.run(spec, ("mpc21", manual.weights("mpc21")), half, cmd)
            report, x = simulate(("standard", "test", spec, cmd), half, 0)
            self.assertEqual(base["counts"], report["counts"])
            np.testing.assert_array_equal(trace[:, :22], x[:, :22])

    def test_keep_losses_and_shared_metrics_separate(self):
        rows = []
        for mask in (0, 1):
            for i, passed in enumerate(([True, True, False], [True, False, True])[mask]):
                rows.append(dict(mask=mask, half=False, group="road", id=str(i), passed=passed,
                                 end="tilt" if mask and i == 1 else "time", rms=10*i+mask,
                                 peak=20, speed=0, yaw=0, stop=0, outer=1, fallback=0, timeout=0,
                                 no_solution=0, invalid=0))
        report = list(compare(rows))[-1]
        self.assertEqual((report["saved"], report["lost"], report["new_failure"]), (1, 1, 1))
        self.assertEqual((report["shared"], report["base_rms"], report["new_rms"]), (1, 0, 1))
