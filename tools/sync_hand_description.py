# ==============================================================================
# Copyright (c) 2025 ORCA Dexterity, Inc. All rights reserved.
#
# This file is part of ORCA Dexterity and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================
"""Maintainer tool: copy the camera rig's hand model out of an orcahand_description checkout.

The rig's solver (experiments/visual_calibration, visual_calibration.hand_model) needs the v2
URDFs and the meshes their links are drawn with. An installed orca_core has no orcahand_description
checkout beside it, so the wheel ships this copy: both URDFs, verbatim, and every mesh a
``<visual>`` names (collision meshes are left out: the solver never reads them), plus the
description's LICENSE and a SOURCE.yaml naming the commit they came from. Run it from a clean
checkout on the commit to pin, then commit the result::

    uv run python tools/sync_hand_description.py ../orcahand_description

``--check`` only compares: exit 1 when the copy differs from the checkout's files or names another commit.
"""
from __future__ import annotations

import argparse
import filecmp
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
DEST = ROOT / "experiments" / "visual_calibration" / "visual_calibration" / "hand_description"
URDFS = ("v2/models/urdf/orcahand_left.urdf", "v2/models/urdf/orcahand_right.urdf")
PACKAGE = "package://orcahand_description/"
REPO = "https://github.com/orcahand/orcahand_description"


def wanted(source: Path) -> list[str]:
    """The files to copy, relative to the checkout: the URDFs, their visual meshes, the LICENSE."""
    meshes = {mesh.get("filename").removeprefix(PACKAGE) for u in URDFS
              for mesh in ET.parse(source / u).getroot().iterfind("link/visual/geometry/mesh")}
    return sorted({*URDFS, *meshes, "LICENSE"})


def _git(source: Path, *args) -> str:
    return subprocess.run(["git", "-C", str(source), *args], capture_output=True, text=True, check=True).stdout


def commit_of(source: Path) -> str:
    """The checkout's commit; refused when its tracked files have changes (the copy would be unpinned)."""
    def git(*args):
        return _git(source, *args)
    if git("status", "--porcelain", "--untracked-files=no").strip():
        raise SystemExit(f"{source} has uncommitted changes: the copy must come from a commit")
    return git("rev-parse", "HEAD").strip()


def main(argv=None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("source", type=Path, help="an orcahand_description checkout")
    p.add_argument("--check", action="store_true", help="only compare the copy with the checkout")
    a = p.parse_args(argv)
    source = a.source.expanduser().resolve()
    files = wanted(source)
    missing = [f for f in files if not (source / f).is_file()]
    if missing:
        raise SystemExit(f"{source} lacks {', '.join(missing)}")
    if a.check:
        have = sorted(str(f.relative_to(DEST)) for f in DEST.rglob("*") if f.is_file() and f.name != "SOURCE.yaml")
        differ = [f for f in files if not (DEST / f).is_file() or not filecmp.cmp(source / f, DEST / f, shallow=False)]
        extra = sorted(set(have) - set(files))
        for f in differ + extra:
            print(f"differs: {f}")
        pinned = (yaml.safe_load((DEST / "SOURCE.yaml").read_text()) or {}).get("commit")
        head = _git(source, "rev-parse", "HEAD").strip()
        if pinned != head:
            print(f"the copy names {pinned}, the checkout is at {head}")
        return 1 if differ or extra or pinned != head else 0
    commit = commit_of(source)
    if DEST.exists():
        shutil.rmtree(DEST)
    for f in files:
        (DEST / f).parent.mkdir(parents=True, exist_ok=True)
        shutil.copyfile(source / f, DEST / f)
    (DEST / "SOURCE.yaml").write_text(yaml.safe_dump(
        {"repo": REPO, "commit": commit, "copied_by": "tools/sync_hand_description.py", "files": files},
        sort_keys=False))
    size = sum((DEST / f).stat().st_size for f in files) / 1e6
    print(f"{len(files)} files ({size:.1f} MB) from {source} at {commit[:12]} -> {DEST.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
