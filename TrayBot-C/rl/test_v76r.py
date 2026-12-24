"""V7.6-R 任务隔离、似然和补偿复测，无需训练。"""

import numpy as np
import torch
import v76_native as native
from v7 import ROOT, logprob
from v76 import Actor
from v76r import FlatPPO, center, factor, rest_inputs, sample, score
from v761_train import M, S


def check():
    torch.manual_seed(2)
    c = Actor()
    w = c.export()
    wc, _ = center(w)
    np.testing.assert_array_equal(w, wc[:-1])
    samples = np.zeros((60, 24), "f")
    samples[18:30, 7] = 0.04
    samples[30:45, 2] = 0.3
    tray = Actor(True).export()
    a = native.replay(w, tray, samples)
    b = native.replay(wc, tray, samples)
    parked = 0
    for old, row in zip(a, b, strict=True):
        x = torch.tensor(row[0])
        np.testing.assert_allclose(
            old[2], c(torch.tensor(old[0])).detach().numpy(), atol=2e-6
        )
        if x[127]:
            parked += 1
            e = x * 0
            e[125:128] = x[125:128]
            expected = c(x).detach().numpy() - c(e).detach().numpy()
            np.testing.assert_allclose(row[2], expected, atol=2e-6)
        else:
            np.testing.assert_allclose(c(x).detach().numpy(), row[2], atol=2e-6)
    assert parked > 0
    assert torch.all(c(rest_inputs())[:, 1] == 0)
    pool = native.ChassisPool(str(ROOT), 930000000)
    pool.separate_parking()
    sigma = np.array([0.06, 0.08], "f")
    for i in (1, 2000, 6500):
        data = sample(pool, i, w, sigma, np.random.default_rng(i))
        np.testing.assert_allclose(
            data[:10, 0, 125:127], rest_inputs()[:, 125:127].numpy(), atol=1e-6
        )
        z = torch.tensor(data.reshape(-1, data.shape[-1]))
        mu, raw = z[:, 2 * S : M].chunk(2, -1)
        scale = FlatPPO.noise_scale(
            type("Test", (), {"quiet": torch.tensor(factor(i))})(), z
        )
        std = torch.tensor(sigma) * scale
        expected = torch.distributions.Normal(mu, std).log_prob(raw).sum(-1)
        torch.testing.assert_close(
            logprob(mu, raw, std) - np.log(2 * np.pi), expected, atol=2e-5, rtol=1e-5
        )
        shift = 0.04 * std
        alt = 1.03 * std
        ratio = (logprob(mu + shift, raw, alt) - logprob(mu, raw, std)).exp()
        baseline = torch.distributions.Normal(mu + shift, alt)
        torch.testing.assert_close(
            ratio,
            (baseline.log_prob(raw).sum(-1) - expected).exp(),
            atol=2e-5,
            rtol=1e-5,
        )
        noise = (raw - mu) / std
        for part in noise[:1280], noise[1280:]:
            assert abs(part.std().item() - 1) < 0.06
        assert np.all(score(data)[data[..., M + 1] > 1] < 0)
    b = np.zeros((1, 1, data.shape[2]), "f")
    b[..., M] = 0.02
    v = score(b)
    for key in (2, 3, 4, 5, 8, 9):
        worse = b.copy()
        worse[..., M + key] = 0.1
        assert score(worse) < v
    b[..., S + 2 + 134] = 0.31 / 0.15
    b[..., S + 1] = 0.25
    assert score(b) == v
    b[..., S + 1] = 1.2
    assert score(b) < v
    print("V7.6-R parked compensation, likelihood, reset and reward OK")


if __name__ == "__main__":
    check()
