import numpy as np
import torch
from v7 import init
from v72 import D, S
from v74 import Grid, M, Sampler, agent, reward
from v74_eval import replay


def check():
    init(432000000)
    for flags in (0, 3, 7):
        actor = agent(flags, device="cpu").actor
        w = actor.export()
        g = Grid()
        s = Sampler(2, 432000000, flags, 1)
        b = s.sample(w, np.zeros((24, 360, 4), "f"), 1.0, False, g)
        m = b[..., M:]
        g.update(b)
        assert g.count.sum() and g.cdf()[-1] == 1
        x = torch.from_numpy(b[..., :D].copy())
        with torch.no_grad():
            y = actor(x.flatten(0, 1))
            torch.testing.assert_close(
                actor(x.flatten(0, 1)[:, actor.perm] * actor.sign), y * actor.flip
            )
        np.testing.assert_allclose(
            y.numpy().reshape(24, -1, 4), b[..., 2 * S : 2 * S + 4], atol=2e-5
        )
        # Arrival, history reset, time alignment and equality of bootstrap and next frame.
        live = m[:, :-1, 1] == 0
        np.testing.assert_array_equal(b[:, :-1, S : 2 * S][live], b[:, 1:, :S][live])
        start = m[..., 26] == 1
        assert start.sum() > 24 and not b[..., 18:22][start].any()
        stick = m[..., 21] >= 2
        assert np.any(abs(b[..., 152] - b[..., 27])[stick] > 0.01)
        for i, j, k in [(27, 52, 3), (28, 53, 1)]:
            prev = np.roll(b[..., i], 1, axis=1)
            prev[start] = 0
            np.testing.assert_allclose((b[..., i] - prev) * k / 0.02, b[..., j], atol=2e-5)
        for task in (2, 3):
            i = np.flatnonzero(m[:, 0, 21] == task)[0]
            c = {"seed": 432000000 + int(i), "arena": False, "sport": task == 3}
            raw = b[i, :12, 152:154].astype(float) * [3, 1]
            _, log = replay(c, w, flags, False, raw.repeat(2, axis=0))
            assert len(log) == 240 and not start[i, 1:12].any()
            np.testing.assert_allclose(log[::20, 8:10], b[i, :12, 27:29] * [3, 1], atol=2e-6)
        b[..., D:S] += 3
        np.testing.assert_array_equal(
            y.numpy(), actor(torch.tensor(b[..., :D]).flatten(0, 1)).detach().numpy()
        )
        a = np.zeros((1, 5, b.shape[-1]), "f")
        a[..., M] = 0.02
        a[..., M + 25] = [0, 0.02, 0.10, 0.10, 0.10]
        a[0, 3:, M + 3] = 0.12
        a[0, 4, M + 1] = 4
        assert (np.diff(reward(a)) < 0).all()
    print("V7.4 actor, reference, mirror, resets, grid, bootstrap and rewards OK")


if __name__ == "__main__":
    check()
