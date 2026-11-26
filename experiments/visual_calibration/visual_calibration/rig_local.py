"""Move the rig's own values edited into the checkout's config.yaml / turntable.yaml into the rig's
rig.yaml (rig_config), once, so the tracked files can go back to the design's:

    python -m visual_calibration.rig_local --import-from-checkout     # from experiments/visual_calibration
    git checkout -- rigs/v1/camera-rig/config.yaml rigs/v1/camera-rig/turntable.yaml

Every value that differs from the files at git HEAD is merged into the rig's rig.yaml (checked and
validated as RigConfig.save_local does); the checkout is not touched.
"""
from __future__ import annotations

import argparse
import os
import subprocess

import yaml

from visual_calibration.rig_config import RigConfig, flat, merged

FILES = {"config.yaml": (), "turntable.yaml": ("turntable",)}


def _changed(head, now) -> dict:
    """The leaves of `now` that differ from `head`, nested."""
    out = {}
    for k, v in (now or {}).items():
        h = (head or {}).get(k) if isinstance(head, dict) else None
        if isinstance(v, dict) and isinstance(h, dict):
            if sub := _changed(h, v):
                out[k] = sub
        elif v != h or not isinstance(head, dict) or k not in head:
            out[k] = v
    return out


def checkout_edits(path: str, run=subprocess.run) -> dict:
    """What the rig folder `path` of the checkout has that git HEAD has not, nested as rig.yaml's
    values (turntable.yaml's under `turntable:`)."""
    out: dict = {}
    for name, under in FILES.items():
        file = os.path.join(path, name)
        if not os.path.exists(file):
            continue
        p = run(["git", "-C", path, "show", f"HEAD:./{name}"], capture_output=True, text=True)
        if p.returncode:
            raise SystemExit(f"git show HEAD:{name} in {path}: {p.stderr.strip()}")
        with open(file) as f:
            edits = _changed(yaml.safe_load(p.stdout), yaml.safe_load(f))
        for k in reversed(under):
            edits = {k: edits} if edits else {}
        out = merged(out, edits)
    return out


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description="The rig's own values (its rig.yaml).")
    ap.add_argument("--import-from-checkout", action="store_true",
                    help="move the values edited into the checkout's config.yaml / turntable.yaml into rig.yaml")
    args = ap.parse_args(argv)
    rig = RigConfig.load()
    if not args.import_from_checkout:
        print(f"{rig.local_path}: " + ("; ".join(f"{k} {v!r}" for k, v in flat(rig.local).items()) or "nothing"))
        return 0
    edits = checkout_edits(rig.path)
    if not edits:
        print(f"{rig.path}: no edits against git HEAD; nothing to move")
        return 0
    path = rig.save_local(edits)
    print(f"Wrote {path}:")
    print("\n".join(f"  {k}: {v!r}" for k, v in flat(edits).items()))
    print(f"Now put the checkout back: git -C {rig.path} checkout -- {' '.join(FILES)}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
