"""整车自由状态下标定局部关节伺服，坐标和时间均取原生记录。"""

from pathlib import Path
import sys
import numpy as np
import v7_native as native
from e6 import ROOT, write


def trial(gains, spec=(0,) * 7, goal=(0,) * 4, n=400, v=0.0, yaw=0.0, half=False):
    pool = native.Pool(str(ROOT), 1, 0, half, False, True, gains)
    x, m, end, I, J, w, g, W, r = pool.probe(spec, goal, n, v, yaw)
    assert w == 420 and g == 60
    assert np.allclose(x[0, :4], np.array(goal) + [(v - W * yaw / 2) / r, (v + W * yaw / 2) / r, 0, 0])
    x = x[:m]
    assert np.all(abs(x[:, 8:16]) <= [8, 8, 4, 4] * 2)
    assert np.array_equal(x[: m // 2 * 2 : 2, 4:8], x[1::2, 4:8])
    for j in range(2):
        i = I[j] + J
        kv, wn, zeta = gains
        rate = np.r_[0, x[1:-1:2, 16 + j]][: len(x[::2])]
        a = np.r_[0, x[1:-1:2, 20 + j]][: len(x[::2])]
        speed = np.r_[0, x[1:-1:2, 18 + j]][: len(x[::2])]
        assert np.allclose(kv * (x[0, j] - rate), x[::2, 4 + j])
        assert np.allclose(i * wn * (wn * (goal[2 + j] - a) - 2 * zeta * speed), x[::2, 6 + j])
    return x, end, np.array(I) + J


def first(cond):
    return int(cond.argmax() + 1) if cond.any() else None


def main(z):
    z.mkdir()
    rows = []
    for kv in (0.3, 0.6, 1.0, 1.5, 2.0, 3.0):
        for target in (3.0, 10.0):
            x, end, _ = trial((kv, 32, 0.85), goal=[target, target, 0, 0], n=200)
            r = x[:, 16]
            rows.append(
                dict(
                    kv=kv,
                    target=target,
                    t90_ms=first(r >= target * 0.9),
                    omega20=r[19],
                    omega100=r[99],
                    max200=r.max(),
                    margin=8 - abs(x[:, 4]).max(),
                    sat=np.mean(abs(x[:, 4] - x[:, 8]) > 1e-8),
                    v100=x[99, 27],
                    end=end,
                )
            )
    write(z / "wheels.tsv", rows)
    rows = []
    for wn in (20, 32, 42, 55):
        for damping in (0.65, 0.9, 1.15):
            gains = (1.0, wn, damping)
            for j in (0, 1):
                goal = [0.0] * 4
                goal[2 + j] = 0.05
                x, end, I = trial(gains, goal=goal, n=200)
                a = x[:, 20 + j]
                rows.append(
                    dict(
                        axis=j,
                        wn=wn,
                        zeta=damping,
                        I=I[j],
                        kp=I[j] * wn**2,
                        kd=2 * I[j] * wn * damping,
                        t90=first(a >= 0.045),
                        q20=a[19],
                        peak=a.max(),
                        peak_rate=abs(x[:, 18 + j]).max(),
                        max_req=abs(x[:, 6 + j]).max(),
                        end=end,
                    )
                )
    write(z / "gimbal.tsv", rows)
    rows = []
    for wn in (20, 32, 42, 55):
        for half in (False, True):
            for test, spec in [("initial", [1, 15, 0, 0, 0, 0, 0]), ("pulse", [1, 0, 0, 0, 60, 0, 0])]:
                x, end, _ = trial((1.0, wn, 0.9), spec, half=half)
                i = first(x[:, 26] >= np.deg2rad(15) - 1e-7)
                assert i and i + 19 <= len(x)
                k = 0 if test == "initial" else i - 1
                b = 1000 * np.linalg.norm(x[:, 22:24], axis=1)
                rows.append(
                    dict(
                        wn=wn,
                        half=half,
                        test=test,
                        ms=k,
                        ball_before=0 if not k else b[k],
                        ball_after=b[k + 19],
                        delta_mm=1000 * np.linalg.norm(x[k + 19, 22:24] - (x[k, 22:24] if k else 0)),
                        tray_deg=np.rad2deg(x[k + 19, 24]),
                        end=end,
                    )
                )
                np.save(z / f"{test}-{wn}-{int(half)}.npy", x)
    write(z / "coupling.tsv", rows)
    u = trial((1.0, 32, 0.9), goal=[1, -1, 0, 0], v=1.25, yaw=0.5)[0]
    assert np.array_equal(u, trial((1.0, 32, 0.9), goal=u[0, :4])[0])
    print("轴序、逐次编码器、绝对和增量目标、双步长检查通过")


if __name__ == "__main__":
    main(Path(sys.argv[1]))
