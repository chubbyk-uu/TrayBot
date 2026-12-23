"""V7-7 只取三次独立续训的末批，不按开发分回选。"""

from pathlib import Path
import sys
import json
import shutil
from e6 import check, read, write, digest
from v7_record import archive
from v41_dual_report import compress
from v6_report import road, manual
from v7_eval import get_plan
from v7_recovery import screen
import numpy as np


def pack(z):
    root = z / "training"
    root.mkdir()
    summary = []
    steps = [
        ("ep2", 400),
        ("ep3", 360),
        ("tune", 1000),
        ("changes", 300),
        ("refine", 300),
        ("hills", 1200),
        ("skip", 360),
    ]
    for idx, offset in enumerate((0, 40000000, 50000000)):
        path = z / f"seed{offset // 10000000}" if offset else z
        dest = root / f"ppo{idx + 1}"
        actors = [path / name / f"actor-{k}.npy" for name, k in steps]
        archive(dest, actors, path / "s1")
        for name in ("r1", "h1"):
            for table in ["drive", "road", "park", "stand"]:
                compress(path / name / (table + ".tsv"), dest / f"{name}-{table}.tsv.gz")
        seed = 203000000 + offset
        (z / str(seed)).mkdir()
        shutil.copyfile(actors[-1], z / str(seed) / "actor.npy")
        scores = read(path / "s1/road.tsv")
        drive = read(path / "s1/drive.tsv")
        for label, g in [("flat", scores[:15]), ("roads", scores[15:]), ("drive", drive)]:
            summary.append(
                dict(
                    arm=f"ppo{idx + 1}",
                    seed=seed,
                    group=label,
                    n=len(g),
                    complete=sum(r["end"] == "time" for r in g),
                    passed=sum(r["passed"] == "True" for r in g),
                )
            )
    write(root / "dev.tsv", summary)
    print(summary)


def report(z, out):
    d = z / "eval"
    out.mkdir(parents=True)
    shutil.copytree(d / "freeze", out / "freeze")
    for suite in ("public", "special", "half", "blind"):
        plan = get_plan(d, suite)
        check(
            plan == [json.loads(line) for line in (d / suite / "plan.jsonl").read_text().splitlines()],
            suite,
        )
        road(d, out, suite)
    manual(d, out)
    shutil.copyfile(d / "timing.tsv", out / "timing.tsv")
    for t in out.glob("*.tsv"):
        # Keep fields with missing data while avoiding trailing tabs in Git.
        if any(line.endswith("\t") for line in t.read_text().splitlines()):
            compress(t, t.with_suffix(".tsv.gz"))
            t.unlink()
    for arm in ("ppo1", "ppo2", "ppo3"):
        check(digest(out / "freeze" / (arm + ".npy")) == digest(z / "training" / arm / "actor.npy"), arm)
    with (out / "sha256.txt").open("x") as f:
        for file in sorted(out.rglob("*")):
            if file.is_file() and file.name != "sha256.txt":
                print(digest(file), file.relative_to(out), sep="  ", file=f)


if __name__ == "__main__":
    z = Path(sys.argv[1])
    if sys.argv[2] == "pack":
        pack(z)
    elif sys.argv[2] == "recover":
        screen(
            z / "training" / "checks",
            [(k, np.load(z / "training" / k / "actor.npy")) for k in ("ppo1", "ppo2", "ppo3")],
        )
    elif sys.argv[2] == "report":
        report(z, Path(sys.argv[3]))
    else:
        raise ValueError(sys.argv[2])
