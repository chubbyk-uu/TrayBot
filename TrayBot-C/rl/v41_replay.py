"""对齐原生驾驶、重新积分和采样器。只清除已验证且可由原始输入再生的逐帧文件。"""

import json
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from e6 import REF, ROOT, check, digest, write
from manual import measure, run
from v4 import load
from v41_idle import HOME


def verify(job):
    dest, case, source, seconds, controller = job
    arena = case != "sport"
    ppo = controller.startswith("ppo")
    quiet = controller.endswith("quiet")
    path = HOME / ("ppo/ppo-16-0.npz" if ppo else "start/start-3.npz")
    c = {"id": case, "arena": arena, "seed": 0, "sport": not arena}
    raw = np.loadtxt(source / "inputs.csv", delimiter=",", skiprows=1)
    check(not raw[:, 2].any() and (np.diff(raw[:, 0]) >= 0).all(), source)
    ix = np.searchsorted(raw[:, 0], np.arange(round(seconds * 100)) * 10000, side="right") - 1
    cmds = np.ascontiguousarray(np.where(ix[:, None] >= 0, raw[ix, 3:5], 0.0))
    dest = dest / (controller + "-" + case)
    target = dest / "check"
    args = ["--terrain", "arena"] if arena else ["--drive-profile", "sport"]
    exe = ROOT / "build/traybot"
    subprocess.run(
        [
            exe,
            "drive",
            "--headless",
            "--controller",
            controller,
            "--inputs",
            source,
            "--duration-s",
            str(seconds),
            "--out",
            dest,
            *args,
        ],
        check=True,
    )
    subprocess.run([exe, "replay", "--verify", "--run", dest, "--out", target], check=True)
    m, x, _ = run(c, ("student-quiet" if quiet else "student", load(path)), False, cmds, enhanced=True)
    r = json.loads((dest / "metrics.json").read_text())
    check(r["trial"]["actor_sha256"] == digest(path) and r["end"] == m["end"] == "time", dest)
    check(r["replay_sha256"] == digest(dest / "replay.bin") == digest(target / "rerun/replay.bin"), dest)
    for key in ("ball_peak_mm", "ball_rms_mm"):
        check(r[key] == m[key], (dest, key, r[key], m[key]))
    cols = ["t_us", "end_us"] + [a + "_" + b for a in ["tau", "req"] for b in "LRPT"]
    csv = dest / "telemetry.csv"
    with csv.open() as f:
        names = f.readline().strip().split(",")
    a = np.loadtxt(csv, skiprows=1, delimiter=",", usecols=[names.index(k) for k in cols])
    check(np.array_equal(a[:, 0], np.arange(len(x)) * 1000) and (a[:, 1] == a[:, 0] + 1000).all(), dest)
    err = np.max(abs(a[:, 2:] - x[:, 14:22]))
    check(err < 1e-10 and not np.diff(x[:, 18:22].reshape(-1, 5, 4), axis=1).any(), (dest, err))
    result = dict(
        **measure(c, controller, False, m, x, cmds),
        max_error=err,
        frames=len(x),
        sha256=digest(path),
        inputs=digest(source / "inputs.csv"),
        replay=r["replay_sha256"],
    )
    (dest / "match.json").write_text(json.dumps(result))
    for folder in (dest, target / "rerun"):
        for name in ("telemetry.csv", "replay.bin", "ir.csv", "mpc.csv"):
            (folder / name).unlink(missing_ok=True)
    return result


if __name__ == "__main__":
    root = Path(sys.argv[1])
    dest = root / "native"
    dest.mkdir()
    cases = [
        ("xbox", REF / "drive-dagger", 60),
        ("sport", REF / "sport", 90),
        ("pad", HOME / "idle", 127.92),
        ("keyboard", REF / "rl-v41-dual/keyboard", 17),
    ]
    with ThreadPoolExecutor(4) as pool:
        rows = list(
            pool.map(
                verify,
                [
                    (dest, k, p, t, a)
                    for k, p, t in cases
                    for a in ("dagger41", "dagger41-quiet", "ppo41", "ppo41-quiet")
                ],
            )
        )
    write(dest / "match.tsv", rows)
    print(len(rows), max(r["max_error"] for r in rows))
