"""在 V5 接入前的 E6 模块上生成开发轨迹摘要。"""

import argparse
from pathlib import Path
import json
from e6 import batch, load_plan
from v5 import batches, digest, hard

if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    with args.out.open("x") as f:
        for half in (False, True):
            for group in batches(load_plan() + hard(), 12):
                plan = [dict(c, spec=dict(c["spec"], half=half)) for c in group]
                rows, traces, _ = batch(plan, "mpc21")
                for r, x in zip(rows, traces, strict=True):
                    print(
                        json.dumps(
                            dict(id=r["id"], half=half, trace=digest(x[: r["counts"]["physics"]]), score=r)
                        ),
                        file=f,
                    )
