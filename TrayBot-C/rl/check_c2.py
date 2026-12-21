"""离线核算奖励。指定训练目录时，另在固定短局中检验价值预测。"""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import torch
from scipy.signal import lfilter

from batch_c import PolicyC, Sample, curriculum
from ppo import advantages
from ppo_c import VALUE_UNIT, SymmetricMLP, reward


def score(*, hz=100, seconds=1.5, speed=0., ball=0., torque=0., gain=.8, failed=False, peak=0.):
    n = round(hz*seconds)
    cost = np.zeros((1, n, 11), np.float32)
    cost[:, :, [0, 1, 3, 4, 8]] = np.array(
        [speed, max(0., speed-.07), ball**2, max(0., ball-.05)**2, 1.])/hz
    cost[0, 0, 7] = peak
    cost[0, :, 9] = gain
    delta = np.zeros((1, n, 4), np.float32)
    delta[..., :2] = torque
    batch = SimpleNamespace(cost=cost, delta=delta, mask=np.ones((1, n), bool),
                            failed=np.array([failed]), metrics=[dict(road=dict(kind="flat", covered=True))])
    return float(reward(batch, (2., 2., 0., 0.)).sum())


def check():
    dv = score(speed=.05)-score(speed=.15)
    dr = score(ball=.015)-score(ball=.03)
    effort = score(seconds=.5)-score(seconds=.5, torque=1.)
    gap = score(seconds=7., speed=.5, ball=.08, peak=.08)-score(seconds=.5, failed=True)
    dt_error = abs(score(hz=100, speed=.15, ball=.03)-score(hz=200, speed=.15, ball=.03))
    assert dv > 5*effort > 0 and dr > 5*effort and gap > 50 and dt_error < 1e-5
    assert abs(score(peak=.1)-score()+2.) < 1e-5
    return dict(speed_gain=dv, ball_gain=dr, effort_cost=effort, completion_gap=gap,
                rate_difference=dt_error)


@torch.no_grad()
def evaluate_critic(directory, jobs):
    state = torch.load(directory/"training.pt", map_location="cpu", weights_only=True)
    policy = PolicyC.load(directory/f"actor-{state['update']:04d}.npz")
    critic = SymmetricMLP(critic=True)
    critic.load_state_dict(state["critic"])
    critic.eval()
    b = Sample(curriculum(77533, 0, 48), policy, short=True, jobs=jobs)
    b.validate()
    rewards = reward(b, policy.caps)
    states = np.concatenate((b.obs[b.mask], b.priv[b.mask]), axis=1)
    pred = critic(torch.from_numpy(states)).numpy()*VALUE_UNIT
    values = np.zeros_like(rewards)
    values[b.mask] = pred
    gamma = .995**(100/b.hz)
    _, target = advantages(rewards, values, b.mask, gamma=gamma, lam=.96**(100/b.hz))
    # Sum observed rewards to termination, without using the critic in the target.
    returns = lfilter([1.], [1., -gamma], rewards[:, ::-1], axis=1)[:, ::-1][b.mask]

    def explained(y):
        return 1.-float((y-pred).var()/y.var()) if y.var() > 1e-12 else None

    return dict(directory=str(directory), update=state["update"], steps=len(returns),
                reward=float(rewards.sum(1).mean()), gae_ev=explained(target[b.mask]),
                mc_ev=explained(returns), rmse=float(np.sqrt(np.mean((pred-returns)**2))))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--critic", type=Path, nargs="+", help="含 training.pt 的训练目录")
    parser.add_argument("--jobs", type=int, default=24)
    args = parser.parse_args()
    print(json.dumps(check(), allow_nan=False))
    for path in args.critic or []:
        print(json.dumps(evaluate_critic(path, args.jobs), allow_nan=False))
