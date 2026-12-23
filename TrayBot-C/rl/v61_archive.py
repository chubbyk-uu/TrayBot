"""压缩逐场数据，不更改浮点表示。运行目录保留失败前的时序。"""

import json
import shutil
import sys
from pathlib import Path
from e6 import check, read, write
from v41_dual_report import compress
from v61_train import SEEDS, BUDGET


def training(z, dest):
    out = dest / "train"
    out.mkdir(parents=True)
    for src in (z / "freeze").iterdir():
        if src.is_file():
            shutil.copyfile(src, out / src.name)
    rows = []
    for seed in SEEDS:
        for hz in (50, 100):
            with (z / f"{hz}-{seed}-free/cases.jsonl").open() as f:
                for batch, line in enumerate(f, 1):
                    v = json.loads(line)
                    check(batch == v["batch"] and len(v["results"]) == 24, "训练批次")
                    for r in v["results"]:
                        rows.append(
                            dict(
                                seed=seed,
                                hz=hz,
                                batch=batch,
                                id=r["id"],
                                end=r["end"],
                                duration_s=r["duration_s"],
                                decisions=r["decisions"],
                                road_pass=r["pass"] if "road" in r else None,
                                ball_rms_mm=r["ball_rms_mm"],
                                ball_peak_mm=r["ball_peak_mm"],
                                positive_J=r["positive_J"],
                            )
                        )
    check(len(rows) == 6 * BUDGET * 24, "训练局数")
    check(
        sum(r["decisions"] for r in rows) == sum(int(r["steps"]) for r in read(out / "updates.tsv")),
        "训练步数",
    )
    write(z / "training.tsv", rows)
    compress(z / "training.tsv", out / "cases.tsv.gz")
    print("训练、开发", len(rows), len(read(out / "dev.tsv")))


def final(z, dest):
    out = dest / "eval"
    out.mkdir(exist_ok=True)
    for src in (z / "report").iterdir():
        if src.name in ("drive.tsv", "windows.tsv", "idle.tsv") or src.name.endswith("-changes.tsv"):
            compress(src, out / (src.name + ".gz"))
        else:
            check(not (out / src.name).exists(), src)
            shutil.copyfile(src, out / src.name)


if __name__ == "__main__":
    z, dest = map(Path, sys.argv[1:3])
    for key in sys.argv[3:]:
        if key == "train":
            training(z, dest)
        elif key == "seal":
            shutil.copytree(z / "eval/freeze", dest / "eval/freeze")
        elif key == "spread":
            shutil.copytree(z / "spread", dest / "spread")
        else:
            check(key == "final", key)
            final(z, dest)
