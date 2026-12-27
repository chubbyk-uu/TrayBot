"""用 5 ms 诊断轨迹对齐同指令窗口和实际左右支撑。精确判定仍用物理拍。"""

import argparse
from collections import defaultdict
from pathlib import Path

import numpy as np
from drive_match import actions
from drive_run import cases
from drive_suite import native
from v8_archive import read, save

HZ = 200
LANE_Y = (0, 10, 14, 18, 22, 27, -10, -14, -18, -22, -26)
LANES = ("center", "slope", "cross", "wave", "mixed", "grip", "step", "groove", "pit", "ripple", "gravel")


def data(root, key):
    a = np.load(root/"traces"/(key+".npy"), allow_pickle=False)
    return dict(zip(native.drive_fields, a.T, strict=True))


def latency(d):
    # Require the crossing to last at least 50 ms.
    def delay(signal, start, limit, sign=1, length=3):
        a = signal[start*HZ:(start+length)*HZ]
        good = np.convolve((sign*a >= sign*limit).astype(int), np.ones(10, int), mode="valid")
        ix = np.flatnonzero(good == 10)
        return 5 * (int(ix[0])+1) if ix.size else ""
    out = {}
    for name, v, w in (("shape", "ref_v", "ref_w"), ("demand", "demand_v", "demand_w"),
                        ("car", "v", "yaw")):
        out.update({name+"_1mps": delay(d[v],1,1.),
                    name+"_brake": delay(abs(d[v]),5,.05,-1),
                    name+"_turn": delay(d[w],9,.54),
                    name+"_flip": delay(d[w],12,0.,-1),
                    name+"_moving": delay(d[w],24,0.,-1,2)})
    return out


def terrain(d):
    # Height is the projected road height under the wheel center. It is
    # separate from contact and never interpreted as a measured normal force.
    h = d["hl"]-d["hr"]
    l, r = d["nl"] > 0, d["nr"] > 0
    hit = ((abs(d["hl"]) > .00001) & l) | ((abs(d["hr"]) > .00001) & r)
    flip = np.flatnonzero((abs(h) >= .002) & (l | r))
    flip = flip[1:][np.diff(np.sign(h[flip])) != 0]
    return hit, h, flip


def series(s, d, key, h, radius):
    x = (d["xl"] + d["xr"])*.5
    gap = s["length"]/s["cycles"]
    # One pass per feature. A missed contact is never counted as success.
    rows = []
    for i in range(s["cycles"]):
        lo = s["start"]+gap*i
        z = (x >= lo) & (x < lo+gap)
        direct = ((abs(d["hl"]) >= .001) & (d["nl"]>0)) | ((abs(d["hr"]) >= .001) & (d["nr"]>0))
        action = np.flatnonzero(z & (abs(h) >= .002) & direct)
        if not len(action):
            continue
        j = int(action[0])
        stop = min(j+100, len(x))
        k = j + np.argmax(radius[j:stop])
        outward = 100*(radius[j]-radius[max(0,j-2)])
        left = d["nl"][j:stop] > 0
        right = d["nr"][j:stop] > 0
        rows.append(dict(key=key, feature=i+1, at_ms=5*(j+1), sign=int(np.sign(h[j])),
                         outward_mm_s=outward, one_air_ms=5*np.count_nonzero(left ^ right),
                         entering_mm=radius[j], by_mm=1000*d["by"][j],
                         vy_mm_s=100000*(d["by"][j]-d["by"][max(0,j-2)]),
                         yaw_cmd=d["raw_w"][j], yaw=d["yaw"][j], v=d["v"][j],
                         high_diff_mm=1000*abs(h[z]).max(), observed_ms=(stop-j)*5,
                         later_peak_mm=radius[k], later_peak_ms=(k-j)*5,
                         roll_deg=np.rad2deg(d["roll"][j]), roll_rate=d["rate_r"][j]))
    return rows


def lane(y):
    if y >= 24:
        return "grip"
    return next((LANES[i] for i, c in enumerate(LANE_Y) if i and abs(y-c)<2), "center")


def manual(s, d, key, h, radius, hit, flip):
    cmd = np.column_stack([d[f"raw_{x}"][::2] for x in ("v", "w")])
    a = actions(cmd, s["sport"])
    # Include the biggest excursion, plus all separated local excursions > 70 mm.
    ordered = np.flatnonzero((radius >= 70) & (radius >= np.roll(radius, 1)) &
                             (radius >= np.roll(radius, -1)))
    peaks = [int(radius.argmax())]
    for k in ordered[np.argsort(-radius[ordered])]:
        if all(abs(k-j) > HZ for j in peaks):
            peaks.append(int(k))
    for k in sorted(peaks):
        j = max(0, k-200)
        z = slice(j, k+1)
        u = slice(j//2, k//2+1)
        left, right = d["nl"][z], d["nr"][z]
        yield dict(key=key, t=(k+1)/HZ, peak_mm=radius[k],
                   x=d["x"][k],y=d["y"][k],lane=lane(d["y"][k]),
                   before_lane=lane(d["y"][j]), lateral=int(abs(d["by"][k])>abs(d["bx"][k])),
                   active_ms=a["active"][u].sum()*10, counter=a["reverse"][u].sum(),
                   fast_turn_ms=a["fast_turn"][u].sum()*10,
                   roll_deg=np.rad2deg(abs(d["roll"][z]).max()),
                   diff_mm=1000*abs(h[z]).max(), flips=((flip>=j)&(flip<=k)).sum(),
                   contact_ms=hit[z].sum()*5, one_air_ms=((left>0)^(right>0)).sum()*5,
                   sat_roll_ms=5*d["sat_roll"][z].sum(), sat_pitch_ms=5*d["sat_p"][z].sum())


def compare(d, s, key, n):
    h0, h, flip = terrain(d)
    r = 1000*np.hypot(d["bx"],d["by"])
    lane_seq = ""
    if s["kind"] == "arena":
        for y in d["y"][::20]:
            label = lane(y)
            if lane_seq.split("/")[-1] != label:
                lane_seq += ("/" if lane_seq else "") + label
    seg = slice(0,n)
    # Trigger on real responses, not merely on a scheduled steering command.
    v, w = d["v"][seg], d["yaw"][seg]
    raw, turn = d["raw_v"][seg], d["raw_w"][seg]
    moving = (raw > .5) & (abs(turn) > .2)
    j = int(np.argmax(r))
    window = slice(max(0,j-299),j+1)
    # Direction of the axle projected onto the horizontal plane. The left wheel
    # points to the left of heading, independent of the roll.
    heading = np.arctan2(d["xr"]-d["xl"], d["yl"]-d["yr"])
    c, st = np.cos(heading.astype(float)), np.sin(heading.astype(float))
    # All 728 development runs have the same D250 pivot 615 mm above the axle.
    fwd, side = .615*np.sin(d["pitch"])*np.cos(d["roll"]), -.615*np.sin(d["roll"])
    ox = d["x"] + c*fwd - st*side
    oy = d["y"] + st*fwd + c*side
    ax = (ox[4:] - 2*ox[2:-2] + ox[:-4]) / .01**2
    ay = (oy[4:] - 2*oy[2:-2] + oy[:-4]) / .01**2
    mid = slice(2,-2)
    along = ax*c[mid]+ay*st[mid]
    lateral = ay*c[mid]-ax*st[mid]
    prior = slice(max(0,j-301), min(len(along),j-1))
    def accel(a):
        return np.sqrt(np.mean(a[prior]**2)) if j >= 2 else ""
    item = dict(key=key, common_s=n/HZ, lane_sequence=lane_seq,
                pivot_fwd_rms=accel(along), pivot_lat_rms=accel(lateral),
                common_v_mae=abs(v-raw).mean(), common_w_mae=abs(w-turn).mean(),
                common_ball_mm=np.sqrt((r[seg]**2).mean()), common_peak_mm=r[seg].max(),
                common_travel_m=abs(v).sum()/HZ,
                contact_ms=h0.sum()*5, high_mm=1000*abs(h).max(), flips=len(flip),
                peak_steer_ms=moving.sum()*5, opposite_ms=(moving & (w*turn<0)).sum()*5,
                one_air_ms=5*np.count_nonzero((d["nl"][window]>0) ^ (d["nr"][window]>0)),
                lat_peak=int(abs(d["by"][j]) > abs(d["bx"][j])),
                pre_roll_deg=np.rad2deg(abs(d["roll"][window]).max()),
                roll_pre_sat=5*d["sat_roll"][window].sum(),
                roll_servo_deg=np.rad2deg(abs(d["gr"][window]-d["goal_r"][window]).max()),
                roll_shape_deg=np.rad2deg(abs(d["target_r"][window]-d["goal_r"][window]).max()))
    events = []
    if s["group"] == "roll":
        events = series(s,d,key,h,r)
        item.update(reached=len(events), flips_hit=sum(b["sign"]!=a["sign"] for a,b in zip(events,events[1:])))
    if s["group"] == "response":
        item.update(latency(d))
    peaks = list(manual(s,d,key,h,r,h0,flip)) if s["group"]=="record" else []
    return item, events, peaks


def main(root):
    plan = cases()
    rows = read(root/"scores.tsv.gz")
    assert len(rows) == len(plan)*12 == len({r["key"] for r in rows})
    groups = defaultdict(list)
    for r in rows:
        groups[r["id"],r["fixed"],r["dt"]].append(r)
    detail, hits, peaks = [], [], []
    for trio in groups.values():
        assert {r["arm"] for r in trio} == {"mpc21", "ppo", "sac"}
        n = min(round(float(r["seconds"])*10000)//50 for r in trio)
        for r in trio:
            k = r["key"]
            s = plan[int(k.split("-")[0])]
            d = data(root, k)
            assert s["id"] == r["id"] and len(d["v"]) >= n > 0
            a,b,c = compare(d,s,k,n)
            detail.append(a)
            hits.extend(b)
            peaks.extend(c)
    for name, out in (("detail",detail), ("hits",hits), ("events",peaks)):
        save(root/(name+".tsv.gz"),out)
        print(name,len(out))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("root",type=Path)
    main(p.parse_args().root)
