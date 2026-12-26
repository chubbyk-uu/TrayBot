"""只读轨迹诊断。分起步、冲击、制动和停车看误差，不重算正式得分。"""
import argparse
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from v76free_eval import actors
from v76pure_eval import save
from v76tray_eval import cases, simulate


def measure(job):
    tag, w, tray, case, out = job
    name, _, _ = case
    report, x = simulate(w, tray, False, case, audit=True)
    r = 1000*np.linalg.norm(x[:, 2:4], axis=1)
    peak = r.argmax()
    if name == "brake/3.0/267" or not report["pass"]:
        np.savez_compressed(out/f"{tag}-{name.replace('/','_')}.npz",
                            start_ms=max(0,peak-1200)+1, trace=x[max(0,peak-1200):peak+301].astype("f"))
    result = []
    # Motion of the ball in tray axes. 31/32 are wheel/tray saturation flags.
    for a, b in ((0,2),(2,4.5),(4.5,5.8),(5.8,7),(7,11),(11,15),(15,16)):
        i, j = int(a*1000), min(int(b*1000),len(r))
        if j <= i:
            break
        z, radius = x[i:j], r[i:j]
        t = int(radius.argmax())
        result.append(dict(arm=tag,id=name,begin=a,end=j/1000,peak_ms=i+t+1,
                    peak_mm=radius[t],rms_mm=np.sqrt(np.mean(radius**2)),
                    x_mm=z[t,2]*1000,y_mm=z[t,3]*1000,
                    pitch_deg=np.rad2deg(z[t,13]),goal_pitch_deg=np.rad2deg(z[t,22]),
                    goal_roll_deg=np.rad2deg(z[t,23]),wheel_sat_ms=int(z[:,31].sum()),
                    tray_sat_ms=int(z[:,32].sum()),peak_tray_nm=np.max(abs(z[:,16:18])),
                    min_headroom_nm=np.min(z[:,33:35]),joint_peak_deg=np.rad2deg(np.max(abs(z[:,:2])))))
    return result


def braking(paths, dest):
    # Training scripts use an infinite plane. Formal brake uses a flat heightfield.
    # Validate the independent plane trace before using it for paired input probes.
    import torch
    from v76 import Actor
    from v76pure_reward import score, terms
    from v76pure_sample import Sampler, inputs, metrics
    name, spec, _ = next(c for c in cases() if c[0] == "brake/3.0/267")
    task = dict(spec, fixed=False, height=830, mode="fixed_mass", seconds=16,
                deck="learned", tilt=0., challenge={})
    models = {}
    histories = {}
    rewards = []
    for tag, p in paths.items():
        folder = Path(p)
        w, tray = actors(folder, "ema", (folder/"chassis-ema.npy").exists())
        _, x = simulate(w, tray, False, (name, dict(spec, test="M3"), None), audit=True)
        y = Sampler([task]).collect(w, tray, count=800)[0]
        m, a = metrics(y), inputs(y)
        np.testing.assert_array_equal(a["target"][:,2:],x[::20,22:24].astype("f"))
        np.testing.assert_array_equal(m["v"],x[19::20,6].astype("f"))
        # Only compare means on complete runs. A reset would mix different drives.
        assert len(y) == 800 and not m["end"][:-1].any() and m["end"][-1] <= 1
        reward = score(y, free=True)
        parts = terms(m, free=True)
        for start, stop in ((0,16),(0,2),(2,4.5),(4.5,11),(11,15),(15,16)):
            s = slice(round(start*50), round(stop*50))
            rewards.append(dict(arm=tag, start=start, stop=stop, steps=len(reward[s]),
                                avg=reward[s].mean(), peak_mm=1000*m["ball_peak"][s].max(),
                                **{k:v[s].mean() for k,v in parts.items()}))
        histories[tag] = (m, a)
        models[tag] = Actor(tray=True)
        torch.nn.utils.vector_to_parameters(torch.from_numpy(tray), models[tag].net.parameters())

    rows = []
    with torch.no_grad():
        for source, (m, a) in histories.items():
            obs = torch.tensor(a["tray"])
            for tag, model in models.items():
                pred = (.48 * torch.tanh(model(obs) / 2)).numpy()
                if tag == source:
                    np.testing.assert_allclose(pred, a["target"][:,2:], atol=2e-6)
                delta = np.rad2deg(pred[:,0]-a["target"][:,2])
                for t0, t1 in ((2,2.4),(2.4,3),(3,3.6),(3.6,4.1),(4.1,4.5),
                               (9,11),(11,11.4),(11.4,12),(12,12.6),(12.6,13.2),(13.2,15)):
                    sl = slice(round(t0*50), round(t1*50))
                    rows.append(dict(history=source, actor=tag, start=t0, end=t1,
                        peak_mm=1000*m["ball_peak"][sl].max(), mean_speed=m["v"][sl].mean(),
                        pitch_deg=np.rad2deg(m["pitch"][sl].mean()),
                        goal_deg=np.rad2deg(pred[sl,0].mean()), delta_deg=delta[sl].mean(),
                        delta_rms_deg=np.sqrt(np.mean(delta[sl]**2))))
    save(dest/"start-plane.tsv",[r for r in rows if r["start"] < 9])
    save(dest/"brake-plane.tsv",[r for r in rows if r["start"] >= 9])
    save(dest/"brake-reward.tsv",rewards)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    p.add_argument("models",nargs="+",help="name=path")
    opt = p.parse_args()
    opt.out.mkdir()
    paths = dict(s.split("=",1) for s in opt.models)
    braking(paths,opt.out)
    targets = [c for c in cases() if c[0] in ("brake/3.0/267", "road/step/160000015",
            "road/groove/160000005", "road/route/160000035", "road/flat/160000045",
            "road/uphill/160000018", "road/flat/160000000")]
    assert len(targets)==7
    jobs = []
    for tag, path in paths.items():
        source = Path(path)
        w, tray = actors(source,"ema",(source/"chassis-ema.npy").exists())
        jobs.extend((tag,w,tray,c,opt.out) for c in targets)
    with ThreadPoolExecutor(6) as pool:
        rows = [r for group in pool.map(measure, jobs) for r in group]
    save(opt.out/"phases.tsv",rows)
    for c in targets:
        for tag in paths:
            r = max((r for r in rows if r["id"]==c[0] and r["arm"]==tag),key=lambda r:r["peak_mm"])
            print(tag,c[0],r["peak_ms"],round(r["peak_mm"],2),r["tray_sat_ms"])
