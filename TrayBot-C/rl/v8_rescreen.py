"""关闭探索，按 V8 正式评测的子集复跑已有底盘。只读开发工况和 EMA。"""

import argparse
from concurrent.futures import ThreadPoolExecutor
from functools import partial
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_grade import grade_row, grades, inputs, metrics, rollout
from v76pure_sample import CHASSIS, STOP_CHASSIS
from v761_eval import evaluate, make_plan
from v761b_eval import measure, roads

BATCHES = range(5000, 9751, 50)
DIRECTIONS = ("uphill", "downhill")


def alternating(common):
    """50 Hz 策略，滑动 20 拍。直流和低幅交替噪声不触发告警。"""
    if len(common) < 20:
        return {"amp25": None, "share25": None, "alarm25": False}
    windows = np.lib.stride_tricks.sliding_window_view(np.asarray(common, float), 20)
    amp = abs((windows[:, ::2] - windows[:, 1::2]).mean(axis=1)) / 2
    energy = windows.var(axis=1)
    fraction = np.divide(amp**2, energy, out=np.zeros_like(amp), where=energy > 1e-14)
    i = amp.argmax()
    return {
        "amp25": amp[i],
        "share25": fraction[i],
        "alarm25": bool(((amp >= 1) & (fraction >= 0.5)).any()),
    }


def hills(w, half):
    specs = [
        s
        for grp in grades(half)
        for s in grp
        if s["grade"] == 12 and s["seconds"] == 40 and s["kind"] in DIRECTIONS
    ]
    assert len(specs) == 40
    for spec, data in zip(specs, rollout(specs, w), strict=True):
        d = data[metrics(data)["episode"] == 0]
        r = grade_row(spec, d)
        m = metrics(d)
        # 只看松杆后的有效区间。feed 已包含目标轮速的物理限幅。
        start = round(r["release_s"] * 50) if r["release_s"] is not None else len(d)
        r.update(alternating(12 * inputs(d)["wheel"][start:, 0]))
        final = len(d) == 2000 and r["end"] == "time"
        r.update(
            sat_after=int((m["sat"][start:] > 0).sum()),
            last_mps=abs(m["v"][-50:]).mean() if final else None,
            final4_mps=abs(m["v"][-200:]).mean() if final else None,
            on_slope=bool(final and r["zone16"] and r["zone40"] and r["late_on_s"] >= 23.999),
        )
        yield r


def screen(root, out, batches):
    out.mkdir()
    plan = [
        c
        for c in make_plan()
        if c[0].startswith("park/")
        or (c[0].split("/")[0] in ("M3", "brake", "slalom") and c[1]["profile"] == "level")
    ]
    road = roads()
    assert (len(plan), len(road)) == (87, 48)
    with ThreadPoolExecutor(20) as pool:
        for step in batches:
            filename = root / f"{step:05d}" / "ema.npy"
            w = np.load(filename)
            assert w.shape in ((CHASSIS,), (STOP_CHASSIS,)) and w.dtype == np.float32 and np.isfinite(w).all()
            flat = list(pool.map(partial(evaluate, pure=True), [(None, "ema", w, False, c) for c in plan]))
            tests = list(
                pool.map(
                    measure, [(None, "ema", w, False, "level", key, dict(s, pure=True)) for key, s in road]
                )
            )
            slopes = list(hills(w, False))
            dest = out / f"{step:05d}"
            dest.mkdir()
            for key, rows in (("flat", flat), ("roads", tests), ("slope", slopes)):
                save(dest / f"{key}.tsv.gz", rows)
            (dest / "ema.sha256").write_text(sha(filename) + "\n")
            seal(dest)
            print(step, len(flat) + len(tests) + len(slopes), flush=True)


def verify(scan, full):
    """初筛与独立全量复核逐场核对，坡停新增诊断项除外。"""
    for name, keys in (
        ("flat", ("id", "profile")),
        ("roads", ("id", "profile")),
        ("slope", ("height", "deck", "mode", "kind", "grade", "seconds")),
    ):

        def key(row, keys=keys):
            return tuple(row[k] for k in keys)

        ref = [r for r in read(full / f"{name}.tsv.gz") if r["half"] == "False"]
        rows = read(scan / f"{name}.tsv.gz")
        index = {key(r): r for r in ref}
        assert len(index) == len(ref)
        for r in rows:
            target = index.pop(key(r))
            for k in r.keys() & target.keys():
                assert r[k] == target[k], (name, key(r), k, r[k], target[k])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--anchors", action="store_true", help="只复跑已知的等时和末批对照")
    parser.add_argument("--remaining", action="store_true", help="只复跑另外 94 份")
    args = parser.parse_args()
    assert not (args.anchors and args.remaining)
    anchors = (6650, 9750)
    screen(
        args.root,
        args.out,
        anchors if args.anchors else [i for i in BATCHES if not args.remaining or i not in anchors],
    )
