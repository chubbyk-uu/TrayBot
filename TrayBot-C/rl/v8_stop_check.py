"""同一组上坡和下坡停车，固定硬件与原评分。另查坡度微变时的振荡。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from v8_archive import read, save
from v8_grade import grade_row, grades, rollout
from v8_rescreen import alternating, hills
from v8_select import stop_stats, summarize
from v76pure_sample import inputs, metrics
from v761_eval import evaluate, make_plan
from v761b_eval import measure, roads


def nearby(w, half):
    base = [
        s
        for g in grades(half)
        for s in g
        if s["kind"] == "uphill" and s["seconds"] == 40 and s["grade"] == 12
    ]
    assert len(base) == 20
    for angle in (11.5, 11.75, 12.25, 12.5):
        specs = [dict(s, grade=angle) for s in base]
        for spec, data in zip(specs, rollout(specs, w), strict=True):
            d = data[metrics(data)["episode"] == 0]
            r = grade_row(spec, d)
            start = round(r["release_s"] * 50) if r["release_s"] is not None else len(d)
            r.update(alternating(12 * inputs(d)["wheel"][start:, 0]))
            yield r


def margin(results):
    return {
        "near_alerts": sum(str(r["alarm25"]) == "True" for r in results),
        "near_complete": sum(r["end"] == "time" for r in results),
        "near_locked": sum(str(r["locked_final"]) == "1" for r in results),
    }


def check(dest, w, batch, full):
    dest.mkdir(exist_ok=True)
    slope = list(hills(w, False))
    save(dest / "slope.tsv.gz", slope)
    row = dict(batch=batch, **stop_stats(slope))
    if full:
        near = list(nearby(w, False))
        save(dest / "near.tsv.gz", near)
        plan = [
            c
            for c in make_plan()
            if c[0].startswith("park/")
            or (c[0].split("/")[0] in ("M3", "brake", "slalom") and c[1]["profile"] == "level")
        ]
        with ThreadPoolExecutor(20) as pool:
            flat = list(
                pool.map(partial(evaluate, pure=True), [(None, "ema", w, False, c) for c in plan])
            )
            road = list(
                pool.map(
                    measure,
                    [
                        (None, "ema", w, False, "level", key, dict(s, pure=True))
                        for key, s in roads()
                    ],
                )
            )
        save(dest / "flat.tsv.gz", flat)
        save(dest / "roads.tsv.gz", road)
        row = summarize(
            batch, {name: read(dest / f"{name}.tsv.gz") for name in ("flat", "roads", "slope")}
        )
        row.update(margin(near))
    return row


def unsafe(row):
    return any(row[k + "_alerts"] or row[k + "_complete"] != 20 for k in ("uphill", "downhill"))


def compare(model, out):
    w = np.load(model)
    out.mkdir()
    groups = []
    for half in (False, True):
        s, n = list(hills(w, half)), list(nearby(w, half))
        save(out / f"stops-{int(half)}.tsv.gz", s + n)
        groups.append(dict(half=half, **stop_stats(s), **margin(n)))
    save(out / "summary.tsv", groups)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("model", type=Path)
    p.add_argument("out", type=Path)
    a = p.parse_args()
    compare(a.model, a.out)
