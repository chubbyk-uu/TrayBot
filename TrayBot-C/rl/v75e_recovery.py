"""Fixed E4 budget. Start from the same frozen V7.5.3 rather than a pilot checkpoint."""

import sys
from pathlib import Path

from v75d_train import train
from v75e import FEATURES, model
from v75e_course import BUDGET, SEED, monitor, recovery

if __name__ == "__main__":
    train(
        Path(sys.argv[1]),
        BUDGET,
        make_model=model,
        make_plan=recovery,
        features=FEATURES,
        version="7.5-E4",
        seed=SEED,
        budget=BUDGET,
        diagnostics=monitor,
    )
