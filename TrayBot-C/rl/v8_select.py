"""复盘 V8-2R 开发记录。看齐三次抽检后才能确认中间一份 EMA。"""

import argparse
from pathlib import Path

import numpy as np
from v8_archive import read, save, seal, sha
from v8_compare import average, finished, ok
from v8_rescreen import BATCHES, DIRECTIONS, verify

TABLES = ("flat", "roads", "slope")


def stats(rows, key, fn):
    values = [float(r[key]) for r in rows if r[key] not in ("", None)]
    assert np.isfinite(values).all()
    return float(fn(values)) if values else None


def stop_stats(slopes):
    results = {}
    for name in DIRECTIONS:
        group = [r for r in slopes if r["kind"] == name]
        assert len({(r["deck"], r["height"], r["mode"]) for r in group}) == len(group) == 20
        completed = [r for r in group if finished(r)]
        assert all(r["distance_mm"] not in ("", None) for r in completed)
        row = {
            "complete": len(completed),
            "locked": sum(int(r["locked_final"]) for r in completed),
            "remain": sum(str(r["on_slope"]) == "True" for r in group),
            "alerts": sum(str(r["alarm25"]) == "True" for r in group),
            "amp25": stats(group, "amp25", max),
            "median_mm": stats(completed, "distance_mm", np.median),
            "p90_mm": stats(completed, "distance_mm", lambda a: np.percentile(a, 90)),
            "max_mm": stats(completed, "distance_mm", max),
            "worst4_mps": stats(completed, "final4_mps", max),
        }
        results.update({name + "_" + k: v for k, v in row.items()})
    return results


def summarize(step, data):
    flat, roads, slope = (data[t] for t in TABLES)
    assert len({r["id"] for r in flat}) == len(flat) == 87
    assert len({r["id"] for r in roads}) == len(roads) == 48
    assert len(slope) == 40 and all(r["half"] == "False" for rows in data.values() for r in rows)
    park = [r for r in flat if r["group"] == "park"]
    fast = [r for r in flat if r["group"] == "M3" and float(r["target"]) == 3]
    assert len(park) == 18 and len(fast) == 10
    row = dict(
        batch=step,
        **{g: sum(ok(r) for r in flat if r["group"] == g) for g in ("M3", "slalom", "brake")},
        flat=sum(ok(r) for r in flat if r["group"] != "park"),
        park=sum(ok(r) for r in park),
        max_mm=stats(park, "net_mm", max),
        speed=average(fast, "speed"),
        yaw=average(fast, "yaw"),
        road=sum(ok(r) for r in roads),
        complete=sum(finished(r) for r in roads),
        **stop_stats(slope),
    )
    row["eligible"] = (
        row["flat"] == 69
        and row["park"] == 18
        and row["speed"] <= 0.020
        and row["road"] >= 32
        and row["complete"] >= 41
        and all(row[d + "_complete"] == 20 and not row[d + "_alerts"] for d in DIRECTIONS)
    )
    return row


def score(group):
    assert len(group) in (1, 3) and all(r["eligible"] for r in group)
    return {
        "center": group[len(group) // 2]["batch"],
        "confirmed": group[-1]["batch"],
        "stable": len(group) == 3,
        "locks": min(r[d + "_locked"] for r in group for d in DIRECTIONS),
        "p90_mm": max(r[d + "_p90_mm"] for r in group for d in DIRECTIONS),
        "road": min(r["road"] for r in group),
        "max_mm": max(r["max_mm"] for r in group),
    }


def rank(r):
    return -int(r["stable"]), -r["locks"], r["p90_mm"], -r["road"], r["max_mm"], r["center"]


def shortlist(scored):
    keep = []
    for r in sorted(scored, key=rank):
        if all(abs(r["center"] - y["center"]) >= 200 for y in keep):
            keep.append(r)
            if len(keep) == 3:
                break
    return keep


class Monitor:
    """只读取已完成的验证。调用方决定是否执行停训建议，不接触训练器和权重。"""

    def __init__(self):
        self.recent = []
        self.windows = []
        self.incumbent = None
        self.stop = None

    def add(self, row):
        step = row["batch"]
        if self.recent and self.recent[-1]["batch"] + 50 != step:
            raise ValueError("抽检批号不连续")
        self.recent = self.recent[-2:] + [row]
        if len(self.recent) == 3 and all(r["eligible"] for r in self.recent):
            window = score(self.recent)
            self.windows.append(window)
            if window["locks"] == 20 and self.stop is None:
                prev = self.incumbent
                if (
                    prev is None
                    or (window["p90_mm"] < prev["p90_mm"] and window["p90_mm"] <= 0.9 * prev["p90_mm"])
                    or (window["p90_mm"] <= prev["p90_mm"] and window["road"] > prev["road"])
                ):
                    self.incumbent = window
        if self.stop is None and self.incumbent and step - self.incumbent["confirmed"] >= 1500:
            self.stop = step
        eligible = [w for w in self.windows if w["locks"] == 20 and w["confirmed"] <= (self.stop or step)]
        return {
            "batch": step,
            "best": self.incumbent["center"] if self.incumbent else None,
            "keep": ",".join(str(w["center"]) for w in shortlist(eligible)),
            "stop": self.stop,
        }


def select(rows, out):
    monitor = Monitor()
    decisions = [monitor.add(row) for row in rows]
    windows = monitor.windows
    singles = [score([r]) for r in rows if r["eligible"]]
    choices = shortlist(windows + singles)
    save(out / "summary.tsv.gz", rows)
    save(out / "early.tsv.gz", decisions)
    save(out / "windows.tsv.gz", sorted(windows + singles, key=rank))
    save(out / "candidates.tsv", choices)
    print(
        "checkpoints", len(rows), "qualified", len(singles), "windows", len(windows), "stop", monitor.stop
    )
    print("candidates", *(r["center"] for r in choices))


def pack(root, scan, out):
    out.mkdir()
    clocks = {int(r["batch"]): r for r in read(root / "time.tsv")}
    fields = {t: [] for t in TABLES}
    records, models = [], []
    for step in BATCHES:
        path = scan / f"{step:05d}"
        for line in (path / "SHA256SUMS").read_text().splitlines():
            checksum, name = line.split()
            assert sha(path / name) == checksum
        model = root / path.name / "ema.npy"
        digest = sha(model)
        assert digest == (path / "ema.sha256").read_text().strip()
        if step in (6650, 9750):
            ref = Path("reference/rl-v82r")
            assert sha(ref / "budgets" / f"sac-{step}.npy") == digest
            verify(path, ref / "eval" / f"sac-{step}")
        models.append(np.load(model))
        data = {k: read(path / f"{k}.tsv.gz") for k in TABLES}
        for k, rows in data.items():
            fields[k].extend(dict(batch=step, **r) for r in rows)
        records.append(dict(**summarize(step, data), elapsed=clocks[step]["elapsed"], sha256=digest))
    assert len({r["sha256"] for r in records}) == len(BATCHES)
    for k, rows in fields.items():
        save(out / f"{k}.tsv.gz", rows)
    np.savez_compressed(out / "models.npz", ema=np.stack(models))
    select(records, out)
    seal(out)


def restore(src, out):
    out.mkdir()
    records = read(src / "summary.tsv.gz")
    weights = np.load(src / "models.npz")["ema"]
    clock = []
    for n, row, w in zip(BATCHES, records, weights, strict=True):
        assert int(row["batch"]) == n
        dest = out / f"{n:05d}"
        dest.mkdir()
        np.save(dest / "ema.npy", w)
        assert sha(dest / "ema.npy") == row["sha256"]
        clock.append({"batch": n, "elapsed": row["elapsed"]})
    save(out / "time.tsv", clock)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    for action, args in (("pack", ("root", "scan", "out")), ("restore", ("src", "out"))):
        cmd = sub.add_parser(action)
        for arg in args:
            cmd.add_argument(arg, type=Path)
    a = parser.parse_args()
    if a.command == "pack":
        pack(a.root, a.scan, a.out)
    else:
        restore(a.src, a.out)
