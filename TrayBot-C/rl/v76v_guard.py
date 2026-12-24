"""复核转向支路和阻力支路能否共用同一组增益。"""

import sys
from pathlib import Path
import numpy as np
from v76v_compare import screen


def variants(w):
    result = {}
    for g in [1.0, 1.25]:
        for y in [0.85, 1.0, 1.15]:
            v = w.copy()
            v[-40:-27] *= y
            v[-26:-13] *= g
            result[f"{g:.2f}-{y:.2f}"] = v
    return result


if __name__ == "__main__":
    screen(Path(sys.argv[2]), variants(np.load(sys.argv[1])))
