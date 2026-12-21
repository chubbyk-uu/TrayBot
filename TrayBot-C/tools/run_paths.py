"""每批实验只写到工程 run 下的新目录。"""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def new_run_target(folder):
    if folder is None:
        return False
    target = Path(folder).resolve()
    return ROOT / "run" in target.parents and not target.exists() and not Path(folder).is_symlink()
