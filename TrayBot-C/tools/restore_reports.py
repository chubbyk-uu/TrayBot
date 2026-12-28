#!/usr/bin/env python3
"""取回 v2.0.0 离线证据，校验完整压缩包后补齐缺少的文件。"""

import argparse
import filecmp
import hashlib
import os
import subprocess
import tempfile
import zipfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
ASSET = "TrayBot-V1-V2-Final-Evidence.zip"
REPO = "chubbyk-uu/TrayBot"
RELEASE = "v2.0.0"


def unpack(archive, checksum, dest, scratch):
    digest = hashlib.sha256()
    with archive.open("rb") as src:
        for block in iter(lambda: src.read(1024 * 1024), b""):
            digest.update(block)
        if digest.hexdigest() != checksum:
            raise ValueError(f"{archive.name} SHA-256 不符，没有修改报告目录")
        src.seek(0)
        missing = []
        with zipfile.ZipFile(src) as z:
            for f in z.infolist():
                name = Path(f.filename)
                if ".." in name.parts or (
                    name != Path("打开报告.html") and name.parts[:2] != ("TrayBot-C", "run")
                ):
                    raise ValueError(f"意外的归档路径 {name}")
                if f.is_dir():
                    continue
                target = dest / name
                if target.is_symlink() or target.resolve() != target:
                    raise ValueError(f"拒绝通过符号链接写入 {target}")
                staged = Path(z.extract(f, scratch))
                if target.exists():
                    if not target.is_file() or not filecmp.cmp(target, staged, shallow=False):
                        raise FileExistsError(f"本地文件有差异，未覆盖 {target}")
                else:
                    missing.append((staged, target))
    # 暂存区在同一文件系统。link 在目标已存在时失败，避免预检后覆盖并发写入。
    for staged, target in missing:
        target.parent.mkdir(exist_ok=True, parents=True)
        os.link(staged, target)
    return len(missing)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, help="使用已下载的证据 ZIP，离线可用")
    args = parser.parse_args()
    lines = (ROOT / "TrayBot-C" / "docs" / "archive" / "TrayBot-V1-V2.sha256").read_text().splitlines()
    expected = {f: sha for sha, f in (line.split() for line in lines)}
    with tempfile.TemporaryDirectory(dir=ROOT, prefix=".restore-") as temp:
        work = Path(temp)
        archive = args.archive
        if archive is None:
            archive = work / ASSET
            url = f"https://github.com/{REPO}/releases/download/{RELEASE}/{ASSET}"
            subprocess.run(
                ["curl", "-q", "-fsSL", "--proto", "=https", "--retry", "3", "--output", archive, url],
                check=True,
            )
        count = unpack(archive, expected[ASSET], ROOT, work)
    print(f"证据校验通过，补齐 {count} 项。报告入口为 {ROOT / '打开报告.html'}")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, zipfile.BadZipFile, subprocess.CalledProcessError) as exc:
        raise SystemExit(f"恢复报告失败。{exc}") from exc
