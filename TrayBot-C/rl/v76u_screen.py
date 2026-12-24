"""逐场核对瞬态支路及合并结果，只用开发集。"""

import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np
from e6 import check, write
from v761b_eval import roads
from v76s_probe import one


def screen(weights, out):
    plan = roads()
    check(len(plan) == 48, "development roads")
    w = np.load(weights)
    with ThreadPoolExecutor(12) as pool:
        rows = list(pool.map(one, [("base", w, n, s) for n, s in plan]))
    write(out, rows)
    print(sum(x["passed"] for x in rows), sum(x["end"] == "time" for x in rows))


if __name__ == "__main__":
    screen(Path(sys.argv[1]), Path(sys.argv[2]))
