"""在冻结副本上关掉纵向修正，区分车速偏置和云台振动。"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import sys
import numpy as np
from e6 import REF, write, check, public, batch
from e6_run import standard
from e6_report import window
from v6_eval import models
from v6 import run
from manual import frozen, commands, run as drive, measure
from v41_idle import stick, measure as rest


def arms():
    yield "mpc21", 100, None
    for arm, hz, w in models(REF / "rl-v6/freeze"):
        if not arm.startswith("episode"):
            continue
        a = np.load(REF / f"rl-v6/credit/{arm}-103100000-16.npy")
        check(not a[-262:-2].any(), "第 16 批含网络动作")
        yield f"pd{hz}", hz, a
        yield arm, hz, w
        cut = w.copy()
        cut[-262:-198] = 0
        cut[-6] = 0
        yield f"cut{hz}", hz, cut


def probe(out):
    out.mkdir()
    routes = [c for c in public() if standard(c)]
    plan = [(c, commands(c)) for c in frozen() if c["id"] in ("idle-0", "mixed-0", "sport-0")]
    plan.append((dict(id="pad", seed=0, arena=True, sport=False), stick()))
    check(len(routes) == 16 and len(plan) == 4, "清单")

    def trial(args):
        (name, hz, w), (c, cmd), half = args
        policy = ("mpc21", np.empty(0, "f")) if w is None else ("outer" + str(hz), w)
        m, x, _ = drive(c, policy, half, cmd, enhanced=True)
        r = measure(c, name, half, m, x, cmd)
        if r["end"] != "time":
            np.savez_compressed(out / f"{name}-{c['id']}-{half}.npz", trace=x[-1000:])
        settled = len(x) >= 24000 and r["end"] == "time" and not np.any(x[-24000:, 8:10])
        s = rest(x[-24000:]) if settled else {}
        return dict(
            half=half,
            case=c["id"],
            arm=name,
            end=r["end"],
            passed=r["passed"],
            net_mm=r["net"] * 1000,
            speed=r["speed"],
            peak=r["peak"],
            ball=r["ball"],
            pitch=s.get("pitch"),
            roll=s.get("roll"),
            hf=s.get("torque"),
            seconds=r["seconds"],
        )

    with ThreadPoolExecutor(20) as ex:
        rows = list(ex.map(trial, [(a, c, h) for h in (False, True) for c in plan for a in arms()]))
    write(out / "probe.tsv", rows)
    rows = []
    for h in (False, True):
        cases = [dict(c, spec=dict(c["spec"], half=h)) for c in routes]
        for name, hz, w in arms():
            if w is None:
                results, x, _ = batch(cases, name)
            else:
                b = run(cases, hz, w, record=True)
                results, x = b.rows, b.trace
            for i, r in enumerate(results):
                s = window(r, x[i, : r["counts"]["physics"]], 1 + h)
                rows.append(
                    dict(
                        arm=name,
                        half=h,
                        id=r["id"],
                        ball=r["ball_rms_mm"],
                        peak=r["ball_peak_mm"],
                        idle_pitch=s["idle_pitch"],
                        idle_roll=s["idle_roll"],
                        passed=r["pass"],
                    )
                )
    write(out / "route.tsv", rows)
    print(len(rows), "route")


if __name__ == "__main__":
    probe(Path(sys.argv[1]))
