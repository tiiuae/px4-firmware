#!/usr/bin/env python3
"""Build the two prodtest targets from isolated, locally patched working sources."""

import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

TARGETS = {"ssrc_imxrt1180-evk_prodtest", "ssrc_salukini_prodtest"}
NUTTX = Path("platforms/nuttx/NuttX/nuttx")
PATCH = Path("Tools/prodtest/patches/netc-prodtest.patch")
POLICY = Path("Tools/prodtest/patches/netc-prodtest.json")


def git(root, *args):
    return subprocess.check_output(["git", "-C", str(root), *args])


def snapshot(source, destination):
    """Copy tracked/current unignored files, including edits and initialized submodules.

    Each repository gets independent Git metadata and shared read-only objects.
    Deleted working files remain deleted; symlinks remain symlinks. No source
    checkout/index is modified, and ignored build products/credentials are excluded.
    """
    subprocess.run(["git", "clone", "--quiet", "--shared", "--no-checkout",
                    str(source), str(destination)], check=True)
    revision = git(source, "rev-parse", "HEAD").decode().strip()
    subprocess.run(["git", "-C", str(destination), "read-tree", revision], check=True)
    submodules = set()
    for entry in git(source, "ls-files", "--stage", "-z").split(b"\0"):
        if entry.startswith(b"160000 "):
            submodules.add(os.fsdecode(entry.split(b"\t", 1)[1]))
    files = git(source, "ls-files", "--cached", "--others", "--exclude-standard", "-z")
    for raw in files.split(b"\0"):
        if not raw:
            continue
        name = os.fsdecode(raw)
        src, dst = source / name, destination / name
        if name in submodules:
            if (src / ".git").exists():
                snapshot(src, dst)
            else:
                dst.mkdir(parents=True, exist_ok=True)
        elif src.is_symlink():
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.symlink_to(os.readlink(src))
        elif src.is_file():
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, dst)
    return revision


def apply_patch(root):
    """Validate the pinned base and apply exactly one tracked patch to staged NuttX."""
    policy = json.loads((root / POLICY).read_text())
    patch = root / PATCH
    actual = hashlib.sha256(patch.read_bytes()).hexdigest()
    if actual != policy["sha256"]:
        raise RuntimeError("PHY patch hash mismatch; review/update its policy")
    if git(root / NUTTX, "rev-parse", "HEAD").decode().strip() != policy["nuttx_revision"]:
        raise RuntimeError("PHY patch NuttX base changed; review/requalify before rebuilding")
    subprocess.run(["git", "-C", str(root / NUTTX), "apply", "--check", str(patch)], check=True)
    subprocess.run(["git", "-C", str(root / NUTTX), "apply", str(patch)], check=True)
    return policy


def build(root, target, make_args):
    """Stage only an exact prodtest target, compile there and publish its artifacts.

    Staging is retained for ELF/debug paths and build provenance. Preparation is
    fresh on each invocation; normal Make targets never call this function.
    """
    if target not in TARGETS:
        raise ValueError("PHY preparation accepts only the two reviewed prodtest targets")
    build_root = root / "build"
    build_root.mkdir(exist_ok=True)
    staging = Path(tempfile.mkdtemp(prefix="phy-" + target + "-", dir=build_root))
    source = staging / "sources"
    revision = snapshot(root, source)
    policy = apply_patch(source)
    provenance = {"source": str(root), "stage": str(source), "target": target,
                  "px4_revision": revision, "patch": policy}
    (source / ".prodtest-phy-build.json").write_text(json.dumps(provenance, indent=2) + "\n")
    environment = os.environ.copy()
    environment["PX4_PHY_BUILD_ROOT"] = str(source)
    # Do not pass an inherited jobserver whose descriptors Python closes.
    environment["MAKEFLAGS"] = re.sub(r"--jobserver-(?:auth|fds)=[^ ]+", "", environment.get("MAKEFLAGS", ""))
    subprocess.run(["make", "-j4", target, *make_args], cwd=source, env=environment, check=True)
    produced = source / "build" / target
    output = build_root / target
    output.mkdir(exist_ok=True)
    for path in produced.iterdir():
        if path.is_file() and path.suffix in {".px4", ".elf", ".map", ".bin"}:
            shutil.copy2(path, output / path.name)
    version = Path("src/lib/version/build_git_version.h")
    (output / version).parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(produced / version, output / version)
    if (produced / "bin_debug").is_dir():
        shutil.copytree(produced / "bin_debug", output / "bin_debug", dirs_exist_ok=True)
    (output / "prodtest-phy-build.json").write_text(json.dumps(provenance, indent=2) + "\n")
    print("PHY production build artifacts:", output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", choices=sorted(TARGETS))
    parser.add_argument("make_args", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    extra = args.make_args[1:] if args.make_args[:1] == ["--"] else args.make_args
    build(Path(__file__).resolve().parents[2], args.target, extra)


if __name__ == "__main__":
    main()
