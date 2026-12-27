"""锁存时刻只作诊断。开机、再起步和原开发成绩分别复核。"""

import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

import numpy as np
from v8_tray_eval import (
    BASIC,
    PROTOCOL,
    basic_ok,
    parking,
    rank,
    screen,
    select,
    start_safe,
)
from v761_eval import restart


def record(**changes):
    r = dict(
        BASIC,
        protocol=PROTOCOL,
        start=0,
        start_safe=18,
        relocked=18,
        complete=69,
        latched=18,
        arena_complete=False,
        road=32,
        road_complete=41,
        fixed_count=30,
        fixed_rms=6.55,
        sport=0,
        **{"pad-arena": 0},
    )
    r.update(changes)
    return r


class Parking(unittest.TestCase):
    def test_slow_or_missing(self):
        x = np.zeros((3000, 26))
        case = ("park/car", {}, None)

        def read():
            return dict(parking(case, x), end="time")

        self.assertFalse(start_safe(read()))
        x[500:, 25] = 1
        self.assertFalse(read()["early"])
        self.assertEqual(read()["ms"], 500)
        self.assertTrue(start_safe(read()))
        x[180:, 25] = 1
        self.assertTrue(read()["early"])
        x[900, 25] = 0
        self.assertFalse(start_safe(read()))
        x[900, 25] = 1
        self.assertFalse(start_safe(dict(read(), end="rim")))

    def test_roll_then_return(self):
        x = np.zeros((3000, 26))
        x[1200, 11] = 0.011
        x[1400:, 25] = 1
        row = parking(("park/car", {}, None), x)
        self.assertEqual(row["first_s_mm"], 0)
        self.assertEqual(row["pre_mm"], 11)
        self.assertFalse(start_safe(dict(row, end="time")))
        x[180:, 25] = 1
        x[950, 10] = 0.010
        self.assertFalse(start_safe(dict(parking(("park/car", {}, None), x), end="time")))

    def test_three_cycles(self):
        spec, cmd = restart(0)
        x = np.zeros((128000, 26))
        case = ("restart/car", spec, cmd)
        for t in (9000, 51000, 93000):
            x[t + 2300 : t + 35000, 25] = 1
        stops = parking(case, x)
        self.assertEqual([r["lock_ms"] for r in stops], [2300] * 3)
        self.assertTrue(all(r["held"] and r["unlock_ms"] == 0 for r in stops))
        short = parking(case, x[:12000])
        self.assertEqual(len(short), 3)
        self.assertFalse(any(r["held"] for r in short))
        self.assertIsNone(short[-1]["lock_ms"])


class Selection(unittest.TestCase):
    def test_time_and_sport_do_not_select(self):
        self.assertEqual(rank(record()), rank(record(start=18, sport=4)))
        self.assertGreater(rank(record()), rank(record(park=13, road=33, start=18)))
        for k in [*BASIC, "relocked", "start_safe"]:
            self.assertFalse(basic_ok(record(**{k: 0})))
        self.assertGreater(rank(record(arena_complete=True)), rank(record(sport=4, road=33)))
        self.assertGreater(rank(record()), rank(record(fixed_count=29, fixed_rms=None)))

    def test_versioned_early_stop_and_best(self):
        for version, best in ((1, 2000), (PROTOCOL, 1500)):
            with tempfile.TemporaryDirectory() as tmp:
                out = Path(tmp)
                for j in (1500, 2000, 2500, 3000):
                    (out / "next").write_text(str(j))
                    (out / "next").replace(out / "resume.pt")
                    row = record() if j == 1500 else record(start=11 if j == 2000 else 3, park=13)
                    row["protocol"] = version
                    with (
                        patch("v8_tray_eval.check", return_value=row) as check,
                        patch("builtins.print"),
                    ):
                        stopped = screen(out, j, None, None, version)
                    self.assertEqual(check.call_args.kwargs["protocol"], version)
                    self.assertEqual(stopped, j == 3000 and version == PROTOCOL)
                self.assertEqual(int((out / "best.pt").read_text()), best)
                history = [json.loads(s) for s in (out / "screens.jsonl").read_text().splitlines()]
                if version == 1:
                    for row in history:
                        del row["protocol"]
                self.assertEqual(select(history)["batch"], best)
        with self.assertRaises(ValueError):
            select([record(), record(protocol=1)])
