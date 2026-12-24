"""固定球纵向冲量的线性参考值。仅离线诊断，不向策略返回任何动作。"""

from pathlib import Path
import json, sys
import numpy as np
from scipy.linalg import expm
from scipy.optimize import linprog
from e6 import ROOT, write, check

sys.path.insert(0, str(ROOT))
from check_design import evaluate, hardware


def bound(c, s, delay):
    r = c["wheel_radius"]
    d, _ = evaluate(c, s.get("height", 830), s.get("mode", "fixed_mass"))
    m, ml, J = d["loaded_kg"], d["ml"], d["J"]
    arm = d["O_z_mm"] * 0.001 - r
    jr = c["reflected_inertia_per_wheel"]
    D = np.array(
        [
            [m + 2 * (d["cylinder_y_I"] + jr) / r**2, ml - 2 * jr / r],
            [ml - 2 * jr / r, J + 2 * jr],
        ]
    )
    # [pitch, delta v, pitch rate, total torque, applied horizontal force]
    A = np.zeros((5, 5))
    A[0, 2] = 1.0
    A[1:3, [0, 3, 4]] = np.linalg.solve(D, [[0, 1 / r, 1], [ml * c["g"], -1, arm]])
    step = expm(0.002 * A)[:3]
    n = 40
    q = np.eye(n + 1)
    state = np.zeros((3, n + 1))
    v, ub, cap = [], [], []
    for i in range(400):
        if i % 10 == 0:
            target = state[1] / r - state[2] + (q[i // 10] if i * 2 >= delay else 0)
        torque = 2 * (target - state[1] / r + state[2])
        ext = q[-1] * (s["challenge"]["push_x_Ns"] / 0.05 if i < 25 else 0.0)
        ub.extend((torque, state[0]))
        cap.extend((16.0, np.deg2rad(35)))
        v.append(state[1])
        state = step @ np.vstack((state, torque, ext))
    # Minimise L1 error. The no-push baseline is exactly on target at t=0.
    # Impose zero terminal error to avoid pushing recovery beyond the scoring window.
    g = np.array(ub)
    b = np.array(cap)
    y = np.array(v)
    mat = np.vstack(
        [
            np.c_[g[:, :n], np.zeros((len(g), 400))],
            np.c_[-g[:, :n], np.zeros((len(g), 400))],
            np.c_[y[:, :n], -np.eye(400)],
            np.c_[-y[:, :n], -np.eye(400)],
        ]
    )
    rhs = np.r_[b - g[:, n], b + g[:, n], -y[:, n], y[:, n]]
    result = linprog(
        np.r_[np.zeros(n), np.ones(400) * 0.002 / 1.3],
        mat,
        rhs,
        np.c_[state[:, :n], np.zeros((3, 400))],
        -state[:, n],
        bounds=[(-12.0, 12.0)] * n + [(0, None)] * 400,
        method="highs",
    )
    check(result.success, result.message)
    x = np.r_[result.x[:n], 1.0]
    check(abs(state @ x).max() < 1e-6 and (abs(g @ x) - b).max() < 1e-6, "infeasible")
    mae = abs(y @ x).sum() * 0.002 / 1.3
    check(abs(mae - result.fun) < 1e-6, "MAE")
    return dict(
        delay_ms=delay,
        ideal_mae=mae,
        peak_delta=abs(y @ x).max(),
        peak_wheel_nm=abs(g[::2] @ x).max() / 2,
        peak_pitch_deg=np.rad2deg(abs(g[1::2] @ x).max()),
    )


if __name__ == "__main__":
    from v761b_eval import roads

    c = hardware(json.loads((ROOT / "traybot.json").read_text()), "d250", None)
    rows = [
        dict(id=n, **bound(c, s, delay))
        for n, s in roads()
        if s.get("challenge", {}).get("push_x_Ns")
        for delay in [0, 20, 40]
    ]
    write(Path(sys.argv[1]), rows)
