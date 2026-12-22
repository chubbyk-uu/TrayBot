"""用静止教师的真实启动观测标定光幕有效位，保持全有效时首层响应。"""

from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
import sys
import numpy as np
import torch
from e6 import write, check
from manual import run
from student import HIDDEN, FRAMES, CHANNELS
from v4 import actor, load
from v41_trim import shift


def sample(w):
    c = dict(seed=86110004, id="neutral", sport=False, arena=False)
    m, x, s = run(c, ("student", w), cmd=np.zeros((80, 2)), enhanced=True, collect=True, mask=15)
    check(m["end"] == "time" and np.max(np.abs(x[:50, 14:18])) < 1e-6, "教师未静止")
    return torch.from_numpy(s[:5, :285])


def fit(w, x):
    net = actor(w, "cpu")
    net.requires_grad_(False)
    first = net.net[0]
    valid = torch.tensor([j * CHANNELS + k for j in range(FRAMES) for k in (24, 25)])
    missing = x[:, valid] - 1.0
    delta = torch.zeros((HIDDEN, FRAMES * 2), requires_grad=True)
    opt = torch.optim.LBFGS(
        [delta], max_iter=100, line_search_fn="strong_wolfe", tolerance_change=1.0e-12
    )

    def predict(z):
        return net.net[1:](first(z) + missing @ delta.T)

    def closure():
        opt.zero_grad()
        mu = 0.5 * (predict(x) + predict(net.reflect(x))[:, net.swap] * net.direction)
        loss = mu.square().sum() + 1.0e-4 * delta.square().sum()
        loss.backward()
        return loss

    opt.step(closure)
    with torch.no_grad():
        first.weight[:, valid] += delta
        first.bias -= delta.sum(1)
    return net.export()


def prepare(dest, paths):
    dest.mkdir()
    notes = []
    for j, p in enumerate(paths):
        w = load(p)
        updated = fit(w, sample(w))

        def one(bias, w=updated, j=j):
            c = dict(seed=86200000 + j, id="neutral", sport=False, arena=False)
            m, x, _ = run(c, ("student", shift(w, bias)), False, np.zeros((4800, 2)), enhanced=True)
            check(m["end"] == "time", "标定局失稳")
            return x[3999, 10], x[-1, 10], np.mean(x[4000:, 6])

        with ThreadPoolExecutor(16) as pool:
            offsets = np.linspace(-0.002, 0.002, 17)
            values = np.array(list(pool.map(one, offsets)))
        cost = np.abs(values[:, 1]) + 48 * np.abs(values[:, 2])
        best = np.argmin(cost)
        for k, (d, (early, end, speed)) in enumerate(zip(offsets, values, strict=True)):
            notes.append(dict(model=j, bias=d, x4=early, x48=end, speed=speed, selected=k == best))
        np.savez(dest / f"start-{j}.npz", weights=shift(updated, offsets[best]), hz=200, ema=True)
        print(j, offsets[best], values[best])
    write(dest / "startup.tsv", notes)


if __name__ == "__main__":
    prepare(Path(sys.argv[1]), [Path(s) for s in sys.argv[2:]])
