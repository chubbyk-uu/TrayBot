"""离线记录工具单测。短输入只检查文件处理与复验约束，不代表任何仿真通过。"""

import gzip
import json
import os
import tempfile
import unittest
from pathlib import Path

from road_repeat import completed_records, same_file, same_plan
from roads import transfer
from traces import compress, open_trace


class Records(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def test_transfer_uses_same_seed_geometry_and_commands_at_both_steps(self):
        cases = list(transfer())
        self.assertEqual(len(cases), 144)
        self.assertEqual(len({c.key for c in cases}), len(cases))
        for seed, (a, b) in enumerate(zip(cases[::2], cases[1::2]), 3600):
            left, right = a.flags(), b.flags()
            self.assertEqual(left[:-1], right[:-1])
            self.assertEqual(left[-2:], ["--dt-ms", "1"])
            self.assertEqual(right[-2:], ["--dt-ms", "0.5"])
            self.assertEqual(int(left[left.index("--seed") + 1]), seed)
            self.assertEqual(a.side == "both", a.kind == "route")
            self.assertIn("--perturb", left)

    def test_round_trip_and_shared_paths(self):
        first = self.root / "telemetry.csv"
        second = self.root / "copy" / first.name
        second.parent.mkdir()
        data = b"t_us,ball_x\n" + b"1000,0.01234\n" * 90000
        first.write_bytes(data)
        os.link(first, second)
        released, stored = compress([first, second])
        self.assertEqual(released, len(data))
        self.assertFalse(first.exists())
        self.assertFalse(second.exists())
        a, b = (p.with_suffix(".csv.gz") for p in (first, second))
        self.assertEqual(a.stat().st_size, stored)
        self.assertTrue(a.samefile(b))
        with open_trace(second) as f:
            self.assertEqual(f.read(), data)
        check = self.root / "other.csv"
        check.write_bytes(data)
        same_file(first, check)
        check.write_bytes(data[:-1] + b"X")
        with self.assertRaises(ValueError):
            same_file(first, check)

    def test_existing_output_never_replaced(self):
        src = self.root / "ir.csv"
        packed = src.with_suffix(".csv.gz")
        src.write_bytes(b"original")
        packed.write_bytes(b"prior")
        with self.assertRaises(FileExistsError):
            compress([src])
        self.assertEqual(src.read_bytes(), b"original")
        self.assertEqual(packed.read_bytes(), b"prior")

    def test_damaged_stream_rejected(self):
        plain = self.root / "ir.csv"
        plain.with_suffix(".csv.gz").write_bytes(gzip.compress(b"abc")[:-4])
        reference = self.root / "reference"
        reference.write_bytes(b"abc")
        with self.assertRaises((OSError, EOFError)):
            same_file(plain, reference)

    def test_only_two_timing_columns_may_differ(self):
        a, b = self.root / "mpc.csv", self.root / "test.csv"
        header = "t_us,solve_us,status,turnaround_us,accel\n"
        a.write_text(header + "10000,58,solved,90,.123\n")
        b.write_text(header + "10000,88,solved,91,.123\n")
        self.assertEqual(same_plan(a, b), 1)
        for line in (
            "10000,58,timeout,90,.123\n",
            "10000,58,solved,90,.124\n",
            "20000,58,solved,90,.123\n",
            "",
            "10000,58,solved,90\n",
        ):
            with self.subTest(line=line):
                b.write_text(header + line)
                with self.assertRaises(ValueError):
                    same_plan(a, b)

    def test_resume_validates_receipts_and_retains_failure(self):
        folder = self.root / "sample" / "v2" / "case"
        (folder / "rerun").mkdir(parents=True)
        meta = {"suite": "sample", "case": "case", "version": "v2", "replay_sha256": "hash"}
        source = [{**meta, "pass": "False"}]
        row = dict(**meta, identical=True, evidence=str(folder), source_pass=False, frames=7)
        journal = self.root / "journal-000.jsonl"
        line = json.dumps(row) + "\n"
        journal.write_text(line + '{"unfinished":')
        proof = folder / "replay.json"
        proof.write_text('{"pass":true,"first_difference":null,"frames":7}')
        (folder / "rerun/metrics.json").write_text(
            '{"valid":true,"pass":false,"replay_sha256":"hash","log_frames":7}'
        )
        self.assertEqual(list(completed_records(self.root, source).values()), [row])
        journal.write_text(line * 2)
        with self.assertRaises(ValueError):
            completed_records(self.root, source)
        journal.write_text(line)
        proof.write_text('{"pass":true,"first_difference":null,"frames":6}')
        with self.assertRaises(ValueError):
            completed_records(self.root, source)


if __name__ == "__main__":
    unittest.main()
