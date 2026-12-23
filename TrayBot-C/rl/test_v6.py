"""验证决策延迟、镜像、标签对齐、部署推理、概率比和奖励方向。"""

import numpy as np
from e6 import load_plan, check
from v6 import run
from v6_reward import rewards


def main():
    for hz in (50, 100):
        p = load_plan()[:2]
        b = run(p, hz, record=True)
        a = b.data
        for i in range(2):
            f = b.frames(i)[10 :: 1000 // hz]
            valid = a[i, : len(f), 114] > 0
            check(valid.sum() > len(f) * 0.95 and np.array_equal(valid, f[:, 26] > 0), "标签错位")
            check(
                np.allclose(
                    a[i, : len(f), 96:100][valid], (f[valid, 22:26] / [0.35, 0.08, 0.16, 0.16]).clip(-1, 1)
                ),
                "限幅",
            )
        initial = rewards(b).sum((1, 2))
        for j in (101, 102, 103, 104, 108, 111, 113):
            old = a[:, :, j].copy()
            a[:, :, j] += 1e-4
            check((rewards(b).sum((1, 2)) < initial).all(), j)
            a[:, :, j] = old
        # Counterfactual costs, no modifications to the simulated vehicle.
        for field, amount, start, end in [
            (101, 0.15, 4, 5),
            (108, 0.20, 5, 6),
            (110, 0.01, 0, 16),
            (111, 0.05, 15, 16),
        ]:
            slab = a[:, start * hz : end * hz]
            copy = slab[:, :, field].copy()
            slab[:, :, field] += amount * slab[:, :, 100]
            check((rewards(b).sum((1, 2)) < initial).all(), field)
            slab[:, :, field] = copy
        b.rows[0]["end"] = "rim"
        check(rewards(b)[0, :, 1].sum() == -50, "失败罚分")
    print("labels and rewards OK")


def inference():
    import torch
    from v6_net import Actor, log_ratio

    torch.manual_seed(6)
    torch.set_num_threads(1)
    actor = Actor()
    with torch.no_grad():
        actor.net[-1].weight.normal_(0, 0.003)
        actor.skip.weight.copy_(torch.tensor([[-0.45, -0.68]]))
        for hz in (50, 100):
            noise = np.random.default_rng(19).normal(0, 0.01, (2, 16 * hz, 4)).astype("f")
            p = load_plan()[:2]
            b = run(p, hz, actor.flat(), noise, record=True)
            z = torch.tensor(b.data[b.valid])
            x = z[:, :48]
            m = actor(x)
            check((m - z[:, 88:92]).abs().max() < 2e-5, "C++")
            check(torch.allclose(actor(x[:, actor.perm] * actor.sign), m * actor.flip), "镜像")
            modified = z.clone()
            modified[:, 48:88] = torch.randn_like(z[:, 48:88]) * 1000
            check(torch.equal(actor(modified[:, :48]), m), "特权输入越界")
            base = torch.distributions.Normal(z[:, 88:92], 0.01)
            proposal = torch.distributions.Normal(m + 0.002, 0.01)
            expected = (proposal.log_prob(z[:, 92:96]) - base.log_prob(z[:, 92:96])).sum(-1)
            check(torch.allclose(log_ratio(z, m + 0.002, 0.01), expected, atol=8e-6), "高斯似然")
            check(not log_ratio(z, z[:, 88:92], 0.01).any(), "ratio")
            for i in range(2):
                f = b.frames(i)
                r = f[10 :: 1000 // hz]
                valid = r[:, 26] > 0
                check(
                    np.allclose(
                        r[valid, 22:26], b.data[i, : len(r), 96:100][valid] * [0.35, 0.08, 0.16, 0.16]
                    ),
                    "动作延迟",
                )
            print(hz, [r["end"] for r in b.rows], initial_reward(b))


def initial_reward(b):
    return rewards(b).sum((1, 2))


if __name__ == "__main__":
    main()
    inference()
    from v6_episode import update

    for sign in (-1, 0, 1):
        u, kl = update(np.zeros(2), np.array([[[1.0, 1.0], [-1.0, -1.0]]]), 1, [[sign, -sign]])
        check((np.sign(u) == sign).all() and kl <= 0.081, "整局更新方向")
