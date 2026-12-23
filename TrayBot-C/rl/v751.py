"""V7.5.1 reward and deterministic diagnostics. No changes to the deployed policy."""

from concurrent.futures import ThreadPoolExecutor

import numpy as np
from e6 import check
from e6_special import fixtures
from manual import commands, frozen, measure
from v71 import tracking
from v74 import M, WORLD, engine, wide_reward
from v74_eval import replay


def reward(b):
    m = b[..., M:]
    v, yaw = m[..., 5], m[..., 6]
    # For zero reference, tracking errors equal the actual mean speeds.
    rest = np.exp(-((v / 0.055) ** 2) - (yaw / 0.10) ** 2)
    settled = ((b[..., 152] == 0) & (b[..., 153] == 0)) * rest
    # Blend the narrow kernel continuously around zero command and low speed.
    quiet = rest * np.exp(-((3 * b[..., 152] / 0.055) ** 2) - (b[..., 153] / 0.10) ** 2)
    extra = (
        0.05 * tracking(v)
        + 0.15 * (0.29 * np.exp(-yaw / 0.65) + 0.24 * np.exp(-yaw / 0.105))
        - 0.06 * (1 - quiet) * np.exp(-m[..., 2] / 0.012**2)
        - 0.025 * settled * np.tanh(m[..., 18] / 0.025)
    )
    scale = m[..., 0] / 0.02 * np.where(m[..., 10] > 0, 0.05, 1.0)
    return (wide_reward(b) + extra * scale).astype("f")


def monitor(w, batch):
    plan = [c for c in fixtures() if c["id"].startswith("M3/") and c["spec"]["speed"] == 3]
    check(len(plan) == 10, "fast M3")
    metrics, data = engine(WORLD)([c["spec"] for c in plan], w)
    rows = []
    for case, m, trace in zip(plan, metrics, data, strict=True):
        x = trace[: m["counts"]["physics"]]
        turn = x[6000:9000, 8]
        reached = np.flatnonzero(x[:, 0] >= 2.95)
        rows.append(
            dict(
                batch=batch,
                case=case["id"],
                end=m["end"],
                speed=m["speed_mae"],
                yaw=m["yaw_mae"],
                rms=m["ball_rms_mm"],
                peak=m["ball_peak_mm"],
                v4500=x[4499, 0] if len(x) >= 4500 else None,
                first295=(reached[0] + 1) / 1000 if reached.size else None,
                turn_peak=turn.max() if len(turn) else None,
                turn_s=len(turn) / 1000,
                passed=m["pass"],
            )
        )

    def long_run(c):
        cmd = commands(c)
        m, x = replay(c, w, WORLD, False, cmd)
        r = measure(c, "v751", False, m, x, cmd)
        return dict(
            batch=batch,
            case=c["id"],
            end=m["end"],
            passed=r["passed"],
            speed=r["speed"],
            yaw=r["yaw"],
            rms=r["ball"],
            peak=r["peak"],
        )

    trials = [c for c in frozen() if c["id"] in ("long-0", "long-1")]
    check(len(trials) == 2 and not any(c["sport"] for c in trials), "standard driving")
    with ThreadPoolExecutor(2) as workers:
        rows.extend(workers.map(long_run, trials))
    return rows


def history(source, out):
    """Rebuild missing monitor rows from a V7.5 training directory."""
    from e6 import REF, read, write

    out.mkdir()
    base = (
        REF / "rl-v75/stage2"
        if source.resolve() == (REF / "rl-v751/baseline").resolve()
        else source
    )
    for row in read(base / "screen.tsv"):
        batch = int(row["batch"])
        ckpt = source / f"checkpoint-{batch}.npy"
        if batch == 4883:
            ckpt = base / "actor.npy"
        elif not ckpt.exists():
            ckpt = base / ckpt.name
        write(out / f"monitor-{batch}.tsv", monitor(np.load(ckpt), batch))


if __name__ == "__main__":
    import sys
    from pathlib import Path

    history(*map(Path, sys.argv[1:]))
