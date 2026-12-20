#!/usr/bin/env python3
"""无损压缩自产的路测逐帧 CSV。原生回放需要的记录全部保持原样。"""

import argparse
import gzip
import os
import shutil
import tempfile
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

NAMES = ("telemetry.csv", "ir.csv")


def open_trace(path):
    """按未压缩时的文件名查找，返回二进制输入流。"""
    if path.name in NAMES and not path.exists():
        return gzip.open(path.with_suffix(".csv.gz"), "rb")
    return path.open("rb")


def compress(group):
    # 分组内是同一 inode 的多个路径。目标已存在时不覆盖。
    source = group[0]
    before = source.stat()
    with tempfile.NamedTemporaryFile(dir=source.parent, prefix=".packed-") as scratch:
        with (
            source.open("rb") as src,
            gzip.GzipFile(fileobj=scratch, mode="wb", filename="", compresslevel=1, mtime=0) as out,
        ):
            shutil.copyfileobj(src, out, 1024**2)
        scratch.flush()
        os.fsync(scratch.fileno())
        with gzip.open(scratch.name, "rb") as unpacked, source.open("rb") as original:
            while True:
                block = original.read(1024**2)
                if block != unpacked.read(1024**2):
                    raise ValueError(f"{source} 解压复核不符")
                if not block:
                    break
        for path in group:
            current = path.stat()
            if (
                not os.path.samestat(before, current)
                or before.st_mtime_ns != current.st_mtime_ns
                or before.st_size != current.st_size
                or path.is_symlink()
            ):
                raise ValueError(f"{path} 在压缩期间发生变化")
        for path in group:
            os.link(scratch.name, path.with_suffix(".csv.gz"))
        for path in group:
            path.unlink()
        return before.st_size if before.st_nlink == len(group) else 0, scratch.tell()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("roots", type=Path, nargs="+", help="已结束并复验过的批次或其子组")
    p.add_argument("--jobs", type=int, default=3)
    p.add_argument("--compress", action="store_true", help="启用逐字节比对，成功后仅保留压缩版 CSV")
    a = p.parse_args()
    if a.jobs < 1:
        p.error("并发数须为正")
    groups = {}
    seen = set()
    for root in a.roots:
        if not root.is_dir() or not root.resolve().is_relative_to(Path("run").resolve()):
            p.error("只接受 run/ 内的已有实验目录")
        for marker in sorted(root.rglob("metrics.json")):
            folder = marker.parent
            if not all((folder / f).is_file() for f in ("replay.bin", "model.xml", "manifest.json")):
                continue
            for name in NAMES:
                src = folder / name
                if not src.is_file() or src.is_symlink() or src.resolve() in seen:
                    continue
                if src.with_suffix(".csv.gz").exists():
                    p.error(f"{src} 已有同名压缩记录，请先核对")
                seen.add(src.resolve())
                stat = src.stat()
                groups.setdefault((stat.st_dev, stat.st_ino), []).append(src)
    print(f"选中 {len(seen)} 条路径，共 {len(groups)} 个文件")
    if a.compress:
        with ThreadPoolExecutor(max_workers=a.jobs) as pool:
            results = list(pool.map(compress, groups.values()))
        print(f"压缩前释放 {sum(a for a, b in results)} 字节，压缩版 {sum(b for a, b in results)} 字节")
    else:
        print("预览完成，未写入。使用 --compress 无损压缩并核对后移除同内容的展开本。")


if __name__ == "__main__":
    main()
