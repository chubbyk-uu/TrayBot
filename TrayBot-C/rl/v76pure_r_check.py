"""同一冻结底盘、初态和标准正态样本下，比较低附着起步与停车再起步。"""
import sys
from pathlib import Path

import numpy as np
from v76pure_audit import table
from v76pure_course import plan
from v76pure_sample import Sampler, inputs, metrics


def probe(out):
    out.mkdir()
    w = np.load("reference/rl-v76/pure/flat/ema.npy")
    rng = np.random.default_rng(1651100000)
    source = [s for b in range(10) for s in plan("1b", b, 1, 9)]
    low = [s for s in source if "wheel_mu" in s["challenge"]]
    restart = [s for s in source if s["task"] == "restart"]
    rows = []
    for mu in (0., .10, .2, .3, .45):
        specs = [dict(s, challenge={**s["challenge"], "wheel_mu": mu}) for s in low] if mu else restart
        if mu in (0., .10):
            z = rng.standard_normal((len(specs), 1600 if not mu else 800, 4), dtype="f")
            z[..., 2:] = 0.
        for label, std in (("off", (0,0)), ("cold", (.19,.28)), ("small", (.045,.065)),
                           ("adaptive", (.045,.065))):
            pool = Sampler(specs)
            runs = []
            for noise in np.split(z, 1 if mu else 2, axis=1):
                if label == "adaptive":
                    x, scale, sigma = pool.adaptive(w, noise, std)
                    np.testing.assert_array_equal(inputs(x)["action"], inputs(x)["mean"] + noise*sigma)
                    np.testing.assert_array_equal(sigma[..., :2],
                        np.maximum(.010, scale[..., :2]*np.asarray(std, dtype="f")))
                else:
                    x = pool.collect(w, noise=noise*np.array([*std,0,0], dtype="f"))
                runs.append(x)
            m = metrics(np.concatenate(runs, axis=1))
            for i,s in enumerate(specs):
                n = int((m["episode"][i]==0).sum())
                rows.append(dict(seed=s["seed"], kind=s["kind"], mu=mu, label=label, steps=n,
                                 survived=n == z.shape[1] and m["end"][i,-1]<=1,
                                 latches=sum(int(t<n and m["parked"][i,t]) for t in (649,1099)) if not mu else 0))
    table(out / "cases.tsv", rows)
    for mu in (0., .10, .2, .3, .45):
        for label in ("off", "cold", "small", "adaptive"):
            r = [x for x in rows if x["mu"]==mu and x["label"]==label]
            print(mu,label,len(r),sum(x["steps"]<=100 for x in r),sum(x["survived"] for x in r),
                  sum(x["latches"] for x in r))


if __name__ == "__main__":
    probe(Path(sys.argv[1]))
