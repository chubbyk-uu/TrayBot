"""飞智原始 64.272 秒另列。两种调度都重放原记录的 6 次迟到。"""
import json
import sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from drive_v22 import rounded
from v8_archive import save


def result(f):
    _, mode, dt, mask = f.name.split("-")
    m = json.loads((f/"metrics.json").read_text())
    assert m["valid"]
    fields = "end_us ball_x ball_y ball_vx ball_vy q_pitch q_roll x y forward yaw ref_v ref_yaw".split()
    with (f/"telemetry.csv").open() as stream:
        names = stream.readline().rstrip().split(",")
        use = [names.index(k) for k in fields]
        d = dict(zip(fields, np.loadtxt(stream, delimiter=",", usecols=use).T, strict=True))
    present = d["end_us"] <= 64272000
    r = np.hypot(d["ball_x"], d["ball_y"])*1000
    v = np.hypot(d["ball_vx"], d["ball_vy"])
    i = int(np.argmax(r[present]))
    j = min(len(r), int(54.e6/int(dt)))-1
    assert np.isclose(m["ball_peak_mm"], r.max())
    return rounded(dict(v22=mask, schedule=mode, dt=int(dt)/1000, end=m["end"],
                        seconds=m["duration_s"], full_peak_mm=r.max(), peak_mm=r[i],
                        peak_s=d["end_us"][i]*1e-6, rms_mm=np.sqrt(np.mean(r[present]**2)),
                        speed_rms=np.sqrt(np.mean(v[present]**2)), speed_max=v[present].max(),
                        vx_at_peak=d["ball_vx"][i], vy_at_peak=d["ball_vy"][i],
                        peak_vy=abs(d["ball_vy"][present]).max(),
                        x54=d["x"][j], y54=d["y"][j], t54=d["end_us"][j]*1.e-6,
                        joint_r_deg=np.degrees(abs(d["q_roll"]).max()),
                        joint_p_deg=np.degrees(abs(d["q_pitch"]).max()),
                        v_mae=abs(d["forward"]-d["ref_v"])[present].mean(),
                        w_mae=abs(d["yaw"]-d["ref_yaw"])[present].mean()))


if __name__ == "__main__":
    root = Path(sys.argv[1])
    with ProcessPoolExecutor(4) as pool:
        data = list(pool.map(result, sorted(root.glob("stick-*-*-*"))))
    save(root/"stick.tsv", data)
    print(len(data), "runs")
