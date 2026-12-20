#!/usr/bin/env python3
"""在 Ubuntu 24.04 x86_64 构建 WSLg 专用 Mesa，保留运行库与构建收据。"""

import argparse
import hashlib
import json
import os
import platform
import subprocess
import tempfile
from pathlib import Path
from urllib.parse import quote, unquote

PROJECT = Path(__file__).resolve().parents[1]
LOCK = PROJECT / "tools/patches/mesa-build-lock.json"
ARCHIVE = "https://launchpad.net/ubuntu/+archive/primary/"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def checked(path, sha):
    if digest(path) != sha:
        raise ValueError(f"文件校验失败 {path.name}")


def build(root, jobs):
    spec = json.loads(LOCK.read_bytes())
    version = spec["ubuntu_source_version"]
    patch = PROJECT / spec["project_patch"]
    checked(patch, spec["project_patch_sha256"])
    root.mkdir(parents=True)
    install = root / "install"
    with (root / "build.log").open("x") as log, tempfile.TemporaryDirectory(dir=root) as scratch:
        work = Path(scratch)
        sysroot = work / "sysroot"
        source = work / "source"
        base = dict(os.environ, PATH="/usr/bin:/bin", PYTHONPATH="", LD_LIBRARY_PATH="", PKG_CONFIG_PATH="")

        def run(*cmd, env=base, cwd=work):
            subprocess.run(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT, check=True, env=env)

        def fetch(name, sha, url):
            file = work / name
            run("curl", "-fsSL", "--retry", "3", "--connect-timeout", "20", "-o", file, url)
            checked(file, sha)
            return file

        for name, sha in spec["downloads"].items():
            remote = f"mesa_{version}.dsc" if name == "mesa.dsc" else name
            fetch(name, sha, f"{ARCHIVE}+sourcefiles/mesa/{version}/{quote(remote)}")
        for name, sha in spec["dependency_packages"].items():
            package, release, arch = unquote(name).rsplit("_", 2)
            filename = f"{package}_{release.split(':')[-1]}_{arch}"
            deb = fetch(name, sha, f"{ARCHIVE}+files/{quote(filename)}")
            run("dpkg-deb", "-x", deb, sysroot)
        run("dpkg-source", "-x", work / "mesa.dsc", source)
        run("patch", "--batch", "--fuzz=0", "-p1", "-i", patch, cwd=source)

        # 开发包中只有链接，运行库由系统提供。仅改临时 sysroot。
        private = sysroot / "usr"
        lib = Path("/usr/lib/x86_64-linux-gnu")
        for link in (sysroot / lib.relative_to("/")).glob("*.so"):
            if link.is_symlink() and not link.exists():
                host = lib / link.readlink()
                if host.is_file():
                    link.unlink()
                    link.symlink_to(host)
        for pc in private.rglob("*.pc"):
            pc.write_text(pc.read_text().replace("prefix=/usr", f"prefix={private}"))
        env = dict(
            base,
            PATH=f"{private}/bin:/usr/bin:/bin",
            PYTHONPATH=f"{private}/lib/python3/dist-packages:{private}/lib/python3.12/site-packages",
            PKG_CONFIG_PATH=f"{private}/lib/x86_64-linux-gnu/pkgconfig:{private}/share/pkgconfig",
            CFLAGS=f"-I{private}/include",
            CXXFLAGS=f"-I{private}/include",
            BISON_PKGDATADIR=f"{private}/share/bison",
        )
        meson = private / "bin/meson"
        run(meson, "setup", "build", source, f"--prefix={install}", *spec["configuration"], env=env)
        run("ninja", "-C", "build", f"-j{jobs}", env=env)
        run(meson, "install", "-C", "build", "--no-rebuild", env=env)
        libs = install / "lib"
        paths = [
            libs / p
            for p in ("libgallium-25.2.8.so", "libgbm.so.1", "libGLX_mesa.so.0", "libEGL_mesa.so.0")
        ]
        for path in paths:
            result = subprocess.run(
                ["ldd", path],
                stdout=subprocess.PIPE,
                stderr=log,
                check=True,
                text=True,
                env=dict(base, LD_LIBRARY_PATH=str(libs)),
            )
            log.write(result.stdout)
            if "not found" in result.stdout:
                raise RuntimeError(f"{path} 缺少依赖")
        record = {
            "source_version": version,
            "libraries_sha256": {p.name: digest(p) for p in paths},
            "runtime_tested": False,
        }
        (root / "build-result.json").write_text(json.dumps(record, indent=2) + "\n")
    print(f"已构建 {install}，请启动图形版核对 graphics.json")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--root", type=Path, default=Path.home() / "opt/agv-mesa-25.2.8")
    p.add_argument("--jobs", type=int, default=6)
    args = p.parse_args()
    root = args.root.resolve()
    distro = platform.freedesktop_os_release()
    if (distro["ID"], distro["VERSION_ID"], platform.machine()) != ("ubuntu", "24.04", "x86_64"):
        p.error("配方仅支持 Ubuntu 24.04 x86_64")
    if args.jobs < 1 or root.exists() or any(c.isspace() or c == ":" for c in str(root)):
        p.error("请指定正的并发数，以及未占用且不含空白、冒号的构建目录")
    try:
        build(root, args.jobs)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as exc:
        p.exit(1, f"{exc}\n构建日志见 {root / 'build.log'}\n")


if __name__ == "__main__":
    main()
