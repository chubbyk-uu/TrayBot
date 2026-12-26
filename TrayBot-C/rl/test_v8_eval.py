"""开发对照的口径检查，不读取公开或留出清单。"""

import json
import tempfile
import unittest
from pathlib import Path

from v8_archive import read, save, sha
from v8_compare import impulses, paired_stats, slopes
from v8_eval import weights


class Comparison(unittest.TestCase):
    def test_clock_uses_only_completed_snapshots(self):
        # Equal elapsed time can fall between any two clock marks. The slower
        # method's actual last model must remain the steps comparison.
        Path("run").mkdir(exist_ok=True)
        with tempfile.TemporaryDirectory(dir="run") as tmp:
            root = Path(tmp)
            for name, cost in (("sac", 1.0), ("ppo", 1.5)):
                d = root / name
                d.mkdir()
                (d / "config.json").write_text(json.dumps(dict(method=name, smoke=False)))
                (d / "initial.npy").write_bytes(b"initial")
                (d / "course.jsonl").write_bytes(b"same")
                times = [
                    dict(batch=n, steps=6144 * n, elapsed=n * cost + (1 if name == "ppo" else 0))
                    for n in range(50, 9751, 50)
                ]
                save(d / "time.tsv", times)
                for n in (6450, 6500, 9750):
                    mark = d / f"{n:05d}"
                    mark.mkdir()
                    (mark / "ema.npy").write_bytes(f"{name}{n}".encode())
                (d / "ema.npy").write_bytes((d / "09750/ema.npy").read_bytes())
                (d / "stage-9750.json").write_text(
                    json.dumps(
                        dict(steps=59904000, ema_sha256=sha(d / "ema.npy"), elapsed=times[-1]["elapsed"])
                    )
                )
            target = root / "budgets"
            target.mkdir()
            weights(root / "sac", root / "ppo", target)
            table = read(target / "budgets.tsv")
            self.assertEqual(
                [r["model"] for r in table],
                ["sac-9750.npy", "sac-9750.npy", "ppo-9750.npy", "ppo-6450.npy"],
            )
            (root / "ppo" / "course.jsonl").write_bytes(b"different")
            with self.assertRaises(AssertionError):
                weights(root / "sac", root / "ppo", target)

    def test_first_exit_and_empty_shared_cohort(self):
        row = dict(
            budget="steps",
            half="True",
            profile="hybrid",
            complete=False,
            shared=False,
            delta_pass=-1,
            common_s=2.5,
        )
        for name in ("sac", "ppo"):
            row.update(
                {
                    name + "_end": "time" if name == "ppo" else "rim",
                    name + "_passed": str(name == "ppo"),
                    name + "_seconds": 16 if name == "ppo" else 2.5,
                }
            )
            for k in ("rms", "peak", "speed", "yaw", "stop"):
                row[name + "_" + k] = 1
                row[name + "_common_" + k] = 2 if k in ("rms", "peak") else None
        summary = {(r["method"], r["cohort"]): r for r in paired_stats([row])}
        self.assertEqual(summary["ppo", "all"]["gains"], 1)
        self.assertEqual(summary["ppo", "survival"]["duration"], 2.5)
        self.assertEqual(summary["ppo", "survival"]["rms"], 2)
        self.assertEqual(summary["sac", "survival"]["speed_n"], 0)
        self.assertIsNone(summary["sac", "passed"]["rms"])
        self.assertEqual(summary["sac", "complete"]["n"], 0)

    def test_coverage_counts(self):
        source = Path("reference/rl-v8")
        grades = list(slopes(read(source / "preflight/grade.tsv.gz")))
        self.assertEqual(len(grades), 54)
        self.assertEqual(sum(r["total"] for r in grades if r["deck"] == "both"), 360)
        for row in grades:
            if row["seconds"] == "40":
                self.assertLessEqual(row["remain"], row["zone16"])
                self.assertLessEqual(row["remain"], row["zone40"])
                self.assertLessEqual(row["locked_mm_n"], row["ended"])
                self.assertLessEqual(row["distance_mm_n"], row["total"])

    def test_impulse_signs(self):
        data = [r for r in read(Path("reference/rl-v8/short/road.tsv.gz")) if r["batch"] == "1850"]
        groups = list(
            impulses(
                [
                    dict(r, half=h, profile=d)
                    for h in ("False", "True")
                    for d in ("level", "follow")
                    for r in data
                ]
            )
        )
        for i in range(0, len(groups), 3):
            self.assertEqual(groups[i]["total"], 4)
            self.assertEqual(sum(g["total"] for g in groups[i + 1 : i + 3]), 4)
            self.assertGreater(groups[i]["impact"], 0)


if __name__ == "__main__":
    unittest.main()
