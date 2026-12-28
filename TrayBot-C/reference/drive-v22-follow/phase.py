"""单列相位复核，不改 800 场清单。固定摇杆时刻，整段移动同一组台阶。"""
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

from drive_detail import terrain
from drive_limits import BASE, FAST, capture, rounded, trace
from drive_run import cases
from v8_archive import save


def event(job):
    i, s, delta, half, mask = job
    hz = 2000 if half else 1000
    k = hz//50
    end, d = trace(dict(s, start=s["start"]+.001*delta), half, False, v22=mask)
    hit, _, _ = terrain(d)
    # 轮心投影在起点以外不代表悬空轮已经落地。分别记录入段和接触。
    entry = np.flatnonzero(.5*(d["xl"]+d["xr"]) >= s["start"]+.001*delta)
    j = int(entry[0]) if entry.size else 0
    contacts = np.flatnonzero(hit)
    r = 1000*np.hypot(d["bx"], d["by"])
    peak = int(np.argmax(r))
    vy = np.r_[np.zeros(k), 50*(d["by"][k:]-d["by"][:-k])]
    vx = np.r_[np.zeros(k), 50*(d["bx"][k:]-d["bx"][:-k])]
    z = int(np.argmax(abs(vy)))
    mx, my = d["bx"][k:]+d["bx"][:-k], d["by"][k:]+d["by"][:-k]
    radial = (vx[k:]*mx+vy[k:]*my)/np.maximum(np.hypot(mx, my), 1.e-10)
    sy = d["by"]
    cross = np.flatnonzero(sy[:-1]*sy[1:] < 0)+1
    cross = cross[(cross >= j) & (cross < peak)]
    cross = cross[-1] if len(cross) else 0
    score = capture(d, end, False, half)
    return rounded(dict(index=i, id=s["id"], shift_mm=delta, dt=1000/hz, v22=mask, end=end,
                        entry=(j+1)/hz if entry.size else "", v=d["v"][j] if entry.size else "",
                        raw_w=d["raw_w"][j] if entry.size else "", yaw=d["yaw"][j] if entry.size else "",
                        contact_s=(contacts[0]+1)/hz if contacts.size else "",
                        roll_deg=score["roll_deg"], joint_deg=np.degrees(abs(d["gr"]).max()),
                        peak_mm=r.max(), peak_s=(peak+1)/hz, y_mm=1000*sy[peak], x_mm=1000*d["bx"][peak],
                        cross_s=(cross+1)/hz if cross else "", cross_vy=vy[cross] if cross else "",
                        vy_max=vy[z], t_vy=(z+1)/hz, out_max=radial.max(), sat_ms=score["roll_sat_ms"],
                        speed_rms=np.sqrt(np.mean(vx[k:]**2+vy[k:]**2)), speed_max=np.hypot(vx, vy).max(),
                        rms_mm=score["rms_mm"], issues=score["issues"]))


if __name__ == "__main__":
    tasks = [(i, s, dx, half, m) for i, s in enumerate(cases())
             if s["sport"] and s["kind"] in ("repeat_step", "alternate_step")
             and s["mm"] == 15 and s["task"] == "counter"
             for dx in (-200, -100, 0, 100, 200) for half in (False, True) for m in (BASE, FAST, FAST | 2048)]
    with ThreadPoolExecutor(12) as pool:
        rows = list(pool.map(event, tasks))
    save(Path(sys.argv[1]), rows)
    print(len(rows), "runs")
