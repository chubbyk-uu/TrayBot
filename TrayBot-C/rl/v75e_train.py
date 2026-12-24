"""Use the same seed, terrain, optimizer, reward and KL safeguard as V7.5-D for E2."""

import sys
from pathlib import Path

from v75d_course import specs
from v75d_train import train
from v75e import FEATURES, model

PILOT = 576


def original(bank):
    return [dict(c, features=FEATURES) for c in specs(bank)]


if __name__ == "__main__":
    train(
        Path(sys.argv[1]),
        PILOT,
        make_model=model,
        make_plan=original,
        features=FEATURES,
        version="7.5-E2",
    )
