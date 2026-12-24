"""原开发清单上的纵向受推与无推对照。"""

import sys
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import numpy as np
from e6 import write
from v761b_eval import roads
from v761b_push import paired

if __name__ == "__main__":
    d = Path(sys.argv[1])
    plan = roads()
    models = {key: np.load(d / key / "actor.npy") for key in sys.argv[2:]}
    with ThreadPoolExecutor(12) as pool:
        table = list(
            pool.map(
                paired,
                [
                    (key, w, h, n, s)
                    for key, w in models.items()
                    for h in (False, True)
                    for n, s in plan
                    if "push_x_Ns" in s.get("challenge", {})
                ],
            )
        )
    write(d / "pulse-review.tsv", table)
    for k in models:
        a = [x for x in table if x["arm"] == k and not x["half"]]
        print(
            k,
            np.round(
                [
                    [
                        x[t]
                        for t in (
                            "speed",
                            "no_push",
                            "impact_mae",
                            "recovery_mae",
                            "sat_ms",
                        )
                    ]
                    for x in a
                ],
                4,
            ),
        )
