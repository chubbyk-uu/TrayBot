"""逐场比较诊断构建的轨迹摘要，排除墙钟计时列。"""

import sys
from pathlib import Path
import hashlib
from e6 import check, read, write, native
from v61 import run
from v61_eval import timing
from v6_eval import models
from v6_pool import cases
from v61_dev import DEV
from v5 import batches


def compare(z, mode):
    check(mode in ("original", "tiny"), mode)
    tiny = z / "tiny"
    check((tiny.resolve() in Path(native.__file__).resolve().parents) == (mode == "tiny"), native.__file__)
    rows = []
    for arm, hz, w in models(z / "eval/freeze"):
        if not arm.startswith("rl"):
            continue
        for half in (False, True):
            plan = [dict(c, spec=dict(c["spec"], half=half)) for c in cases(DEV, 48)]
            for group in batches(plan):
                b = run(group, hz, w, record=True)
                for i, r in enumerate(b.rows):
                    n = r["counts"]["physics"]
                    x = b.trace[i, :n]
                    digest = hashlib.sha256()
                    for a in (x[:, :27], x[:, 30:]):
                        digest.update(a.tobytes())
                    rows.append(
                        dict(
                            id=r["id"],
                            arm=arm,
                            half=half,
                            end=r["end"],
                            passed=r["pass"],
                            sha256=digest.hexdigest(),
                        )
                    )
    dest = z / "report" / f"{mode}-trace.tsv"
    write(dest, rows)
    if mode == "tiny":
        prior = read(z / "report/original-trace.tsv")
        changed = [r["id"] for r, p in zip(read(dest), prior, strict=True) if r != p]
        print("轨迹不一致", len(changed), changed[:3])
        check(len(rows) == 192 and not changed, "轨迹有变化")
        (tiny / "freeze").symlink_to((z / "eval/freeze").resolve(), target_is_directory=True)
        timing(tiny)
        (tiny / "timing.tsv").rename(z / "report/tiny-timing.tsv")


if __name__ == "__main__":
    compare(Path(sys.argv[1]), sys.argv[2])
