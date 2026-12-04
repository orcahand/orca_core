"""The hand as the camera sees it: the orcahand_description URDF + link meshes.

The source of truth is the repo ``orcahand_description`` (v2 URDF and STLs). This
package ships a copy pinned to one of its commits (``hand_description/``, its
SOURCE.yaml; refreshed with orca_core's tools/sync_hand_description.py), so an
installed orca_core needs no checkout; ``ORCAHAND_DESCRIPTION`` points at a
checkout instead (then the only place looked). Joint angles are degrees in
the URDF's own axis convention (not orca_core's motor signs), keyed by the
name without the side prefix (``index_mcp``). Lengths in metres.

The hand is the hand with its silicone skin: every link is all its visual meshes, the printed
part and, where it has one, its skin (palm, proximal phalanges, fingertips; a mesh file naming
"skin", as the console's 3D view tells them apart). The camera sees the skin, so the fit, the
overlays and the collision checks all use it. The fingertip skin is the same mesh for every hand
(silicone and touch tips have the same shape); a better measured tip is a new mesh in
orcahand_description, nothing here. Every solve records the model it fitted (provenance).
"""
from __future__ import annotations

import os
import re
import subprocess
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from dataclasses import dataclass
from functools import cached_property
from pathlib import Path

import numpy as np
from orca_core.kinematics.transforms import Transform, rotation_about_axis

DESCRIPTION_ENV = "ORCAHAND_DESCRIPTION"
BUNDLED = Path(__file__).resolve().parent / "hand_description"     # the pinned copy this package ships
HAND_MODEL = "skin"         # what the rig fits: every link with its silicone skin (runs before 30 Nov 2026: bones only)
SKIN = re.compile("skin", re.IGNORECASE)                            # a skin's mesh file names it


def description_root() -> Path | None:
    """The hand model's root (v2/models/urdf below it): the orcahand_description checkout
    $ORCAHAND_DESCRIPTION names, else the copy this package ships; None when that one has none."""
    env = os.environ.get(DESCRIPTION_ENV)
    root = Path(env) if env else BUNDLED
    return root if (root / "v2" / "models" / "urdf").is_dir() else None


def bundled_commit() -> str | None:
    """The orcahand_description commit the shipped copy was taken from (its SOURCE.yaml)."""
    from orca_core.utils.utils import read_yaml
    try:
        return (read_yaml(str(BUNDLED / "SOURCE.yaml")) or {}).get("commit")
    except Exception:                         # unreadable: the copy is still what it is
        return None


def description_commit(root: Path | None = None) -> str | None:
    """The orcahand_description commit the hand model comes from: the shipped copy's (SOURCE.yaml),
    or the checkout's HEAD ("+dirty" when its v2/models has changes); None when it can't be told."""
    root = root or description_root()
    if root is None:
        return None
    if Path(root).resolve() == BUNDLED.resolve():
        return bundled_commit()
    try:
        git = ["git", "-C", str(root)]
        head = subprocess.run([*git, "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10, check=True).stdout.strip()
        dirty = subprocess.run([*git, "status", "--porcelain", "--", "v2/models"], capture_output=True, text=True,
                               timeout=10, check=True).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None
    return head + ("+dirty" if dirty else "") if head else None


def provenance() -> dict:
    """What a solve fitted, for the files a run writes (run.yaml, est.json, accuracy.json):
    {"hand_model": HAND_MODEL, "orcahand_description": its commit}. A file without `hand_model` was
    fitted to the bones only."""
    return {"hand_model": HAND_MODEL, "orcahand_description": description_commit()}


def read_stl(path: Path) -> np.ndarray:
    """Unique vertices of a binary STL, (n, 3), in the file's units."""
    data = path.read_bytes()
    count = int.from_bytes(data[80:84], "little")
    tris = np.frombuffer(data, dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]),
                         count=count, offset=84)
    return np.unique(tris["v"].reshape(-1, 3).astype(float), axis=0)


def _origin(node) -> Transform:
    o = node.find("origin") if node is not None else None
    if o is None:
        return Transform.identity()
    xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
    rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
    return Transform.from_xyz_rpy(xyz, rpy)


@dataclass(frozen=True)
class Joint:
    name: str
    type: str
    parent: str
    child: str
    origin: Transform
    axis: np.ndarray
    limits_deg: tuple[float, float] | None


@dataclass(frozen=True)
class Visual:
    path: Path
    origin: Transform
    scale: np.ndarray

    @property
    def skin(self) -> bool:
        return bool(SKIN.search(self.path.name))


class HandModel:
    """Kinematic tree + visual meshes of one hand: `parts`, per link every visual mesh (the printed
    part, then its silicone skin where it has one); links without a mesh are not in it."""

    def __init__(self, urdf: Path, side: str):
        self.urdf, self.side = urdf, side
        root = ET.parse(urdf).getroot()
        package = urdf.parents[3]                    # .../orcahand_description
        prefix = f"{side}_"

        def short(n):
            return n.removeprefix(prefix)

        self.parts: dict[str, tuple[Visual, ...]] = {}
        for link in root.findall("link"):
            vs = []
            for vis in link.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is not None:
                    rel = mesh.get("filename").split("orcahand_description/", 1)[1]
                    vs.append(Visual(package / rel, _origin(vis), np.array([float(s) for s in mesh.get("scale", "1 1 1").split()])))
            if vs:
                self.parts[short(link.get("name"))] = tuple(vs)

        self.joints: dict[str, Joint] = {}
        for j in root.findall("joint"):
            limit = j.find("limit")
            axis = j.find("axis")
            self.joints[short(j.get("name"))] = Joint(
                short(j.get("name")), j.get("type"), short(j.find("parent").get("link")),
                short(j.find("child").get("link")), _origin(j),
                np.array([float(v) for v in (axis.get("xyz") if axis is not None else "1 0 0").split()]),
                None if limit is None else (np.rad2deg(float(limit.get("lower"))), np.rad2deg(float(limit.get("upper")))))
        children = {j.child for j in self.joints.values()}
        self.base = next(j.parent for j in self.joints.values() if j.parent not in children)
        self._order = self._topological()

    @classmethod
    def load(cls, side: str = "right", root: Path | None = None) -> HandModel:
        root = root or description_root()
        if root is None:
            raise FileNotFoundError(f"no hand model: {DESCRIPTION_ENV} names no orcahand_description checkout "
                                    f"(v2/models/urdf), or this package lacks its copy {BUNDLED}")
        return cls(root / "v2" / "models" / "urdf" / f"orcahand_{side}.urdf", side)

    def _topological(self) -> list[Joint]:
        order, frontier = [], [self.base]
        while frontier:
            parent = frontier.pop()
            for j in self.joints.values():
                if j.parent == parent:
                    order.append(j)
                    frontier.append(j.child)
        return order

    @cached_property
    def movable(self) -> list[str]:
        return [j.name for j in self._order if j.type in ("revolute", "continuous")]

    def link_poses(self, q_deg: Mapping[str, float]) -> dict[str, Transform]:
        """Every link's pose in the base link (the forearm) frame."""
        poses = {self.base: Transform.identity()}
        for j in self._order:
            pose = poses[j.parent] @ j.origin
            angle = q_deg.get(j.name, 0.0) if j.type != "fixed" else 0.0
            if angle:
                pose = pose @ Transform.from_rotation_translation(
                    rotation_about_axis(j.axis, np.deg2rad(angle)), np.zeros(3))
            poses[j.child] = pose
        return poses

    @property
    def skins(self) -> dict[str, tuple[Visual, ...]]:
        """Per link that has one, its silicone skin's meshes."""
        return {l: sk for l, vs in self.parts.items() if (sk := tuple(v for v in vs if v.skin))}

    def mesh(self, link: str) -> np.ndarray:
        """The link's mesh vertices (every part, its skin too) in the link frame, metres."""
        if link not in self._meshes:
            self._meshes[link] = np.vstack([v.origin.apply_to_points(read_stl(v.path) * v.scale) for v in self.parts[link]])
        return self._meshes[link]

    @cached_property
    def _meshes(self) -> dict[str, np.ndarray]:
        return {}

    def fingertip(self, finger: str) -> tuple[str, np.ndarray]:
        """(distal link, the tip point in it): the mesh vertex furthest along the
        last joint's distal direction (+z of the distal link), of the part and its skin: the thumb's
        is its skin's apex (3.4 mm from the printed part's), a finger's its printed tip (it sticks out
        past the skin). So the thumb's tip errors from 30 Nov on measure another point than older ones
        (the offline tip and map studies, not on this branch)."""
        link = "thumb_dp" if finger == "thumb" else f"{finger}_dp"
        verts = self.mesh(link)
        return link, verts[np.argmax(verts[:, 2])]
