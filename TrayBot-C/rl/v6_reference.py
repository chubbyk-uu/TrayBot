"""记录拆分前后同一 V2.1 的完整机械状态与执行链，剔除墙钟计时列。"""

import sys
from pathlib import Path
from e6 import load_plan, write
from v5 import hard, rollout, digest


def probes():
    return hard() + load_plan()[:12]


def main(out):
    rows = []
    for half in (False, True):
        plan = [dict(c, spec=dict(c["spec"], half=half)) for c in probes()]
        b = rollout(plan, record=True)
        for j, r in enumerate(b.rows):
            rows.append(
                dict(
                    id=r["id"],
                    half=half,
                    end=r["end"],
                    passed=r["pass"],
                    ticks=len(b.frames(j)),
                    sha256=digest(b.frames(j)[:, :84]),
                )
            )
    write(out, rows)


if __name__ == "__main__":
    main(Path(sys.argv[1]))
