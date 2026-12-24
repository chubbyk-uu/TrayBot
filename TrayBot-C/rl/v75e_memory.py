"""固定 D 的权重，分别验证速度与转弯期间的记忆衰减。"""

import sys
from pathlib import Path

import numpy as np
from e6 import REF, check, read, write
from v72_gate import gate
from v74 import engine
from v74_eval import manual
from v75d import MEMORY
from v753_roads import roads

D = REF / "rl-v75d"
SPEED = 128
CROSS = 256


def run(out):
    out.mkdir()
    summary = []
    for name, flags in [
        ("base", MEMORY),
        ("speed", MEMORY | SPEED),
        ("turn", MEMORY | CROSS),
        ("both", MEMORY | SPEED | CROSS),
    ]:
        path = out / name
        sim = engine(flags)
        gate(D / "actor.npy", path, evaluate=sim)
        manual(D, path, flags, "v75d")
        roads(path / "roads", [("park", D)], evaluate=sim)
        if name == "base":
            for key in ["manual.tsv", "scores.tsv", "roads/scores.tsv", "park.tsv"]:
                check(
                    (path / key).read_bytes()
                    == (
                        (D if key.startswith("roads") else D / "park") / key
                    ).read_bytes(),
                    key,
                )

        def part(key, half, path=path):
            return [q for q in read(path / (key + ".tsv")) if q["half"] == str(half)]

        for half in (False, True):
            m = part("manual", half)
            std = [q for q in m if q["sport"] == "False" and q["case"] != "pad"]
            sport = [q for q in m if q["sport"] == "True"]
            r = part("roads/scores", half)
            check(len(std) == 20 and len(sport) == 4 and len(r) == 48, "size")

            def passed(a):
                return sum(q["passed"] == "True" for q in a)

            row = {
                "arm": name,
                "half": half,
                "road": passed(r),
                "finished": sum(q["end"] == "time" for q in r),
                "flat": passed(part("scores", half)),
                "standard": passed(std),
                "sport": passed(sport),
                "sport_ended": sum(q["end"] != "time" for q in sport),
                "yaw": np.mean([float(q["yaw"]) for q in std]),
                "speed": np.mean([float(q["speed"]) for q in std]),
                "rms": np.mean([float(q["ball"]) for q in std]),
                "park": part("park", half)[0]["net_mm"],
            }
            summary.append(row)
    write(out / "summary.tsv", summary)


if __name__ == "__main__":
    run(Path(sys.argv[1]))
