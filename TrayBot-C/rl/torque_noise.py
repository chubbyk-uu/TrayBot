"""E2.5-F 只在训练时扰动六帧实发力矩。随机源与抽样、网络初始化隔离。"""
import math

import torch

from student import CHANNELS, FRAMES

VARIANTS = ("noise", "spectrum", "both")
NOISE_STD = .03
AMPLITUDE = .02
FREQUENCIES = (40, 55, 70, 80, 90, 95, 100, 100)
# At t the previous delivered torque was issued at t-1 ms. Under 5 ms hold,
# the six 4 ms history taps refer to decisions n-5, n-4, n-3, n-2, n-1, n-1.
TAPS = (4, 3, 2, 1, 0, 0)


class TorqueNoise:
    def __init__(self, mode, seed, device):
        if mode not in VARIANTS:
            raise ValueError("未知抗振实验")
        self.noise = mode != "spectrum"
        self.penalty = mode != "noise"
        self.device = device
        self.gaussian = torch.Generator(device=device).manual_seed(seed+2000000)
        self.probe = torch.Generator(device=device).manual_seed(seed+3000000)
        self.columns = torch.tensor([j*CHANNELS+k for j in range(FRAMES) for k in range(26, 30)],
                                    device=device)
        # Both quadratures at the lower frequencies. At Nyquist the sine vanishes.
        waves = []
        for hz in FREQUENCIES:
            a = torch.tensor(TAPS, dtype=torch.float64)*(math.pi*hz/100)
            waves.append(a.cos())
            if hz != 100:
                waves.append(a.sin())
        self.waves = torch.stack(waves).float().to(device)

    def draw(self, n):
        # Draw outside CUDA graph replay so the random values change with the batch.
        inputs = []
        if self.noise:
            inputs.append(NOISE_STD*torch.randn(n, FRAMES*4, device=self.device, generator=self.gaussian))
        if self.penalty:
            j = torch.randint(len(self.waves), (n,), device=self.device, generator=self.probe)
            signs = torch.randint(2, (n, 1, 4), device=self.device, generator=self.probe)
            wave = self.waves.index_select(0, j).unsqueeze(-1)
            inputs.append((AMPLITUDE*wave*(2*signs-1)).flatten(1))
        return tuple(inputs)

    def shift(self, x, delta):
        return x.index_copy(1, self.columns, x.index_select(1, self.columns)+delta)

    def forward(self, net, x, draws):
        # The penalty uses the clean observation, also in the combined condition.
        mu = net.mean(self.shift(x, draws[0]) if self.noise else x)
        if not self.penalty:
            return mu, 0.
        d = draws[-1]
        plus, minus = net(torch.cat((self.shift(x, d), self.shift(x, -d)))).chunk(2)
        return mu, .25*(plus-minus).square().mean()
