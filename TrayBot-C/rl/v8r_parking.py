"""核对 12° 上坡停车。从松开指令前一秒起逐拍保留到首次终止。"""

import argparse
from pathlib import Path

import numpy as np
from v8_archive import read, save
from v8_grade import first, grades, inputs, metrics, native, rollout


def record(model, result, out):
    weight = np.load(model)
    refs = read(result / "slope.tsv.gz")
    log = []
    traces = []
    for half in (False, True):
        tests = [
            s
            for group in grades(half)
            for s in group
            if s["seconds"] == 40 and s["grade"] == 12 and s["kind"] == "uphill"
        ]
        assert len(tests) == 20
        for spec, data in zip(tests, rollout(tests, weight), strict=True):
            data = data[metrics(data)["episode"] == 0]
            m, x = metrics(data), inputs(data)
            (r,) = [
                v
                for v in refs
                if all(
                    v[k] == str(spec[k])
                    for k in ("half", "deck", "seconds", "height", "mode", "kind", "grade")
                )
            ]
            n = len(data)
            assert r["end"] == native.reasons[int(m["end"][-1])]
            assert abs((n - 1) * 0.02 + float(m["dt"][-1]) - float(r["survived"])) < 1e-8
            release = first((m["raw_v"] == 0) & np.maximum.accumulate(m["raw_v"] != 0))
            mask = np.arange(n) >= release
            lock = first(mask & (m["parked"] > 0.5))
            sat = first(mask & (m["sat"] > 0))
            clip = first(mask & (abs(x["chassis"][:, 123]) >= 5))

            def time(i):
                return round(i * 0.02, 3) if i is not None else None

            log.append(
                {
                    "case": len(log),
                    "height": spec["height"],
                    "mode": spec["mode"],
                    "deck": spec["deck"],
                    "half": half,
                    "release": time(release),
                    "lock": time(lock),
                    "sat": time(sat),
                    "clip": time(clip),
                    "min_v": m["v"][mask].min(),
                    "max_v": m["v"][mask].max(),
                    "end": r["end"],
                    "survived": r["survived"],
                    "v_last": m["v"][-1],
                }
            )
            sel = slice(release - 50, n)
            cols = {
                "case": np.full(n, len(log) - 1),
                "time": np.arange(n) * 0.02,
                "ref": m["ref_v"],
                "v": m["v"],
                "pitch_deg": np.degrees(m["pitch"]),
                "lean_deg": np.degrees(m["lean"]),
                "position": m["x"],
                "latch": m["parked"],
                "encoder_input": x["chassis"][:, 123] * 0.15,
                "common": x["mean"][:, 0],
                "sat": m["sat"],
                "peak": m["wheel_peak"],
                "slip": m["slip"],
            }
            traces.extend(
                dict(zip(cols, vals, strict=True))
                for vals in zip(*(c[sel] for c in cols.values()), strict=True)
            )
    save(out / "hill-stop.tsv.gz", log)
    save(out / "hill-traces.tsv.gz", traces)
    print("12 degree uphill runs", len(log), "tilt", sum(r["end"] == "tilt" for r in log))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for k in ("model", "result", "out"):
        p.add_argument(k, type=Path)
    a = p.parse_args()
    a.out.mkdir()
    record(a.model, a.result, a.out)
