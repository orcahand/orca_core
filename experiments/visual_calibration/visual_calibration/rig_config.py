# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""The camera rig for visual calibration: ``rigs/<version>/<name>/config.yaml``
(design values and solver settings) in the repo, and the rig's own files
(``calibration.yaml``: what the solver found; ``turntable_calibration.yaml``)
in its folder under ORCA_HOME (rig_home).

What differs from rig to rig (its cameras' serials, the holes they are bolted in, its board's USB
serial, a tuned focus) lives in the rig's folder, not the tracked files: the keys of
``<rig folder>/rig.yaml`` (but rig_home's own, RIG_FILE_KEYS), nested as in config.yaml
(turntable.yaml under ``turntable:``), are laid over them at load (`RigConfig.local`). Every key must be one of the
tracked files' (LOCAL_NEW_KEYS excepted), of the same kind, and the result must validate;
`RigConfig.save_local` merges new values in. A camera's exposure is the rig design's, never a rig's
own (RIG_FIXED_UVC): one in rig.yaml is ignored at load and dropped at the next save. Without a rig id, the rig is the one this computer
has a rig.yaml for (rig_home.local_rig_id) when turntable.yaml pins no board or that rig.yaml's
board, else the one turntable.yaml pins (local_rig_mismatch says why, the doctor shows it)."""

import copy
import logging
import math
import os
from collections.abc import Mapping
from dataclasses import dataclass, field

from orca_core.utils.utils import _version_sort_key, read_yaml, write_yaml_atomic

from visual_calibration import rig_home

logger = logging.getLogger(__name__)

DEFAULT_RIG_NAME = "camera-rig"
DEFAULT_CAMERA = "a"            # the old single `camera:` block; holds the gauge (its CAD azimuth)
DEFAULT_TOWER = "v1"            # the `calibration_object:` block as written
ANGLE_TOLERANCE_DEG = 1e-6
CALIBRATION_FILE = "calibration.yaml"
TURNTABLE_CALIBRATION_FILE = "turntable_calibration.yaml"
DEFAULT_RECALIBRATE_DAYS = 3.5  # twice a week, unless config.yaml says otherwise
LOCAL_FILE = rig_home.RIG_FILE  # <rig folder>/rig.yaml: its keys are laid over config.yaml ...
RIG_FILE_KEYS = rig_home.RIG_FILE_KEYS   # ... but these, rig_home's record of the board
LOCAL_NEW_KEYS = (("cameras", "*", "uvc", "device", "location"),)   # set by a rig, left out of config.yaml
HAND_STUDY_DEFAULTS = {"mask_only_max": 0.15, "mask_only_max_camera": {"b": 0.20}, "min_views_per_camera": 2,
                       "mask_only": "abort", "plate_speed_deg_s": 30.0, "plate_settle_s": 0.0,
                       "hand_speed_deg_s": 45.0, "baseline_max_px": {"right": 6.0, "left": 6.0}}   # config.yaml `hand_study`
HAND_RUN_SPEED_MAX = {"plate_speed_deg_s": 60.0, "hand_speed_deg_s": 90.0}   # what a rig may set at most
MASK_ONLY_MODES = ("abort", "warn")
RIG_LOCAL_UVC = ("absolute_focus",)            # tuned by the full rig calibration, kept in rig.yaml
RIG_FIXED_UVC = ("absolute_exposure_time", "auto_exposure_mode", "auto_exposure_priority")   # the exposure:
                                                # config.yaml's only (28 Nov); in rig.yaml (tuned before) ignored
_warned_fixed: set = set()
_warned_left: set = set()


class RigConfigError(ValueError):
    pass


NO_PLATE = "none"               # plate.model of a plate with no outline: its masks are scored as they come
NO_OUTLINE = (NO_PLATE, "auto")  # ... and auto (the plate told from the photos offline; no mask outline)


def plate_outline(raw: Mapping) -> dict | None:
    """The plate on the turntable, {radius_mm, z_under_mm}: a disc round the axis from its top face (z 0)
    down to z_under_mm (plate frame), config.yaml plate.outline[plate.model] (rig.yaml may change
    plate.model, never add an outline: rig_config.check_local). None for a config without `plate:`
    (copies of the rig from before it) or with model none or auto (NO_OUTLINE). RigConfigError for any other model without an
    outline: masks scored as if there were no plate, and the frame-edge drop counting it, must not pass
    unnoticed (2 Dec: rev9's r 125 plate on a tree that knows only rev7's)."""
    p = raw.get("plate")
    if not p:
        return None
    if not isinstance(p, Mapping):
        raise RigConfigError(f"plate: a mapping (model, outline), not {p!r}")
    model, outlines = p.get("model"), p.get("outline") or {}
    if model in NO_OUTLINE:
        return None
    if not isinstance(outlines, Mapping):
        raise RigConfigError(f"plate.outline: a mapping of model to {{radius_mm, z_under_mm}}, not {outlines!r}")
    if not isinstance(model, str) or model not in outlines:
        known = ", ".join(map(str, outlines)) or "no model"
        raise RigConfigError(f"plate.model {model!r} has no outline: config.yaml plate.outline has {known} "
                             f"(an outline goes into config.yaml in this tree; rig.yaml cannot add one), "
                             f"or plate.model {NO_PLATE} for a plate without one")
    o = outlines[model]
    try:
        r, z = float(o["radius_mm"]), float(o.get("z_under_mm") or 0.0)
    except (TypeError, KeyError, ValueError, AttributeError):
        r, z = float("nan"), 0.0
    if not r > 0.0 or not z <= 0.0:
        raise RigConfigError(f"plate.outline.{model} must be {{radius_mm: > 0, z_under_mm: <= 0}}, not {o!r}")
    return {"radius_mm": r, "z_under_mm": z}


def plate_record(raw: Mapping) -> dict:
    """The plate on the turntable as a run records it at its start (run.yaml `plate`): {model,
    outline}, the outline {radius_mm, z_under_mm} or None (plate_outline). Its solves mask with
    this, not with whatever plate the rig says when they run (hand_study.estimate.run_plate)."""
    p = raw.get("plate")
    model = p.get("model") if isinstance(p, Mapping) else None
    return {"model": None if model is None else str(model), "outline": plate_outline(raw)}


def recorded_outline(record: Mapping) -> dict | None:
    """A run's recorded plate (plate_record) as plate_outline gives it, checked as config.yaml's
    outlines are: RigConfigError for one that is not {radius_mm > 0, z_under_mm <= 0}."""
    o, model = record.get("outline"), str(record.get("model") or "recorded")
    if o is None:
        return None
    return plate_outline({"plate": {"model": model, "outline": {model: o}}})


def pinned_board(tracked: Mapping) -> str | None:
    """The rig board's USB serial the tracked turntable.yaml pins (board.usb_serial), None: any board."""
    return ((tracked.get("turntable") or {}).get("board") or {}).get("usb_serial")


def local_rig_mismatch(tracked: Mapping) -> str | None:
    """Why this computer's one rig.yaml (rig_home.local_rig_id) is not taken for the rig: it names
    another board than the one turntable.yaml pins. None: no pin, no single rig.yaml, or that one
    is the pinned board's (its folder or its board_serials)."""
    rid, pin = rig_home.local_rig_id(), pinned_board(tracked)
    if not rid or not pin or rid == pin:
        return None
    serials = rig_home.board_serials(read_yaml(str(rig_home.rig_dir(rid) / LOCAL_FILE)) or {})
    if pin in serials:
        return None
    return (f"this computer's one rig folder, {rid}, is for {'board ' + ', '.join(sorted(serials)) if serials else 'no board named'}"
            f", not the board turntable.yaml pins ({pin}): the pinned board's folder is used")


def _home_of(tracked: dict, rig_id: str | None) -> str | None:
    """The rig's folder: `rig_id`'s; else the one rig this computer has a rig.yaml for, unless
    turntable.yaml pins another board (local_rig_mismatch); else the rig of the board turntable.yaml
    pins. None: no id; RigConfigError when the rig folders contradict each other (rig_home.RigConflictError)."""
    try:
        if rig_id:
            return str(rig_home.rig_dir(rig_id))
        local = None if local_rig_mismatch(tracked) else rig_home.local_rig_id()
        return str(rig_home.rig_dir(local or rig_home.rig_id(pinned_board(tracked))))
    except rig_home.RigConflictError as e:
        raise RigConfigError(str(e)) from e
    except rig_home.RigIdError:
        return None


def without_fixed_uvc(local: dict, where: str) -> dict:
    """`local` (rig.yaml's values) without the camera controls only config.yaml sets (RIG_FIXED_UVC,
    in cameras.<c>.uvc or the old camera.uvc), each one left out said once a file; a block left
    empty by it goes too."""
    out, dropped = copy.deepcopy(local), []
    cams = out.get("cameras")
    blocks = [(f"cameras.{c}", cams, c) for c in cams] if isinstance(cams, dict) else []
    blocks += [("camera", out, "camera")] if isinstance(out.get("camera"), dict) else []
    for name, parent, key in blocks:
        block = parent[key]
        uvc = block.get("uvc") if isinstance(block, dict) else None
        if not isinstance(uvc, dict) or not set(uvc) & set(RIG_FIXED_UVC):
            continue
        dropped += [f"{name}.uvc.{k}: {uvc.pop(k)}" for k in RIG_FIXED_UVC if k in uvc]
        if not uvc:
            del block["uvc"]
        if not block:
            del parent[key]
    if isinstance(cams, dict) and not cams and dropped:
        del out["cameras"]
    if dropped and where not in _warned_fixed:
        _warned_fixed.add(where)
        logger.warning("%s: %s ignored: the exposure is the rig design's (config.yaml), never a rig's own",
                       where, ", ".join(dropped))
    return out


def save_rig_local_uvc(rig: "RigConfig", values: Mapping[str, Mapping]) -> str:
    """Write the controls the full rig calibration tuned, {camera: {control: value}} (RIG_LOCAL_UVC,
    ints in uvcc units), into the rig's rig.yaml as cameras.<c>.uvc.<control>: RigConfig.save_local,
    so every later load of the rig (and so every preflight) sets them over config.yaml's. An
    exposure (RIG_FIXED_UVC: a tuning staged before 28 Nov) is left out, never written."""
    values = {c: {k: v for k, v in controls.items() if k not in RIG_FIXED_UVC} for c, controls in values.items()}
    bad = {k for v in values.values() for k in v} - set(RIG_LOCAL_UVC)
    if bad:
        raise RigConfigError(f"rig.yaml keeps only {', '.join(RIG_LOCAL_UVC)}, not {', '.join(sorted(bad))}")
    return rig.save_local({"cameras": {str(cam): {"uvc": {k: int(v) for k, v in controls.items()}}
                                       for cam, controls in values.items() if controls}})


def _staged(raw: dict, uvc: Mapping[str, Mapping] | None) -> dict:
    """`uvc` {camera: {control: value}} but the exposure (RIG_FIXED_UVC) as a layer over the merged
    config (the old `camera:` block is "a")."""
    uvc = {c: {k: x for k, x in (v or {}).items() if k not in RIG_FIXED_UVC} for c, v in (uvc or {}).items()}
    if not any(uvc.values()):
        return {}
    if raw.get("cameras"):
        return {"cameras": {c: {"uvc": dict(v)} for c, v in uvc.items() if c in raw["cameras"] and v}}
    return {"camera": {"uvc": dict(uvc[DEFAULT_CAMERA])}} if uvc.get(DEFAULT_CAMERA) else {}


def in_checkout() -> bool:
    """This code runs from an orca_core checkout (experiments/visual_calibration/visual_calibration),
    not from an installed wheel (visual_calibration beside orca_core in site-packages). As doctor.IN_CHECKOUT."""
    root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
    return os.path.isfile(os.path.join(root, "pyproject.toml")) and os.path.isdir(os.path.join(root, "orca_core"))


def rigs_dir() -> str:
    """The tracked rigs: experiments/visual_calibration/rigs in a checkout, visual_calibration/rigs
    in an installed orca_core (the wheel puts them inside the package)."""
    here = os.path.dirname(os.path.abspath(__file__))
    inside = os.path.join(here, "rigs")
    return inside if os.path.isdir(inside) else os.path.join(os.path.dirname(here), "rigs")


def get_rig_path(name: str = DEFAULT_RIG_NAME, version: str | None = None) -> str:
    """The rig's directory; the newest version that has `name` when `version` is None."""
    root = rigs_dir()
    versions = [version] if version else sorted(
        (v for v in os.listdir(root) if os.path.isdir(os.path.join(root, v))), key=_version_sort_key, reverse=True)
    for v in versions:
        path = os.path.join(root, v, name)
        if os.path.isdir(path):
            return path
    raise FileNotFoundError(f"No rig {name!r}{f' in {version}' if version else ''} under {root}")


def _as_list(value) -> list[float]:
    return [] if value is None else [float(v) for v in (value if isinstance(value, list) else [value])]


def _search_entries(node: dict, where: str):
    """Every {bound, sigma} leaf of solver.search, with its dotted path."""
    if "bound" in node:
        yield where, node
        return
    for key, child in node.items():
        if not isinstance(child, dict):
            raise RigConfigError(f"{where}.{key}: expected {{bound, sigma}}")
        yield from _search_entries(child, f"{where}.{key}")


def _kind_of(value) -> str:
    return ("mapping" if isinstance(value, dict) else "list" if isinstance(value, list) else
            "true/false" if isinstance(value, bool) else "number" if isinstance(value, (int, float)) else
            "text" if isinstance(value, str) else "null" if value is None else type(value).__name__)


def _new_key(keys: tuple) -> bool:
    return any(len(keys) == len(n) and all(a in ("*", b) for a, b in zip(n, keys)) for n in LOCAL_NEW_KEYS)


def check_local(tracked: dict, local, where: str, keys: tuple = ()) -> None:
    """RigConfigError unless every key of `local` is one of `tracked` (LOCAL_NEW_KEYS excepted) with
    a value of its kind (a number for a number, any plain value for a null)."""
    if not isinstance(local, dict):
        raise RigConfigError(f"{where}: {'.'.join(keys) or 'the file'} must be a mapping, not {_kind_of(local)}")
    for k, v in local.items():
        at = (*keys, str(k))
        name = ".".join(at)
        if k not in tracked:
            if not _new_key(at):
                raise RigConfigError(f"{where}: {name} is not in the rig's config.yaml / turntable.yaml (a typo?)")
            if isinstance(v, (dict, list)):
                raise RigConfigError(f"{where}: {name} must be a plain value")
            continue
        t, want = tracked[k], _kind_of(tracked[k])
        if isinstance(t, dict):
            check_local(t, v, where, at)
        elif t is None:
            if isinstance(v, (dict, list)):
                raise RigConfigError(f"{where}: {name} must be a plain value, not {_kind_of(v)}")
        elif _kind_of(v) != want:
            raise RigConfigError(f"{where}: {name} is {_kind_of(v)} ({v!r}); config.yaml has {want} ({t!r})")


def merged(base: dict, over: dict) -> dict:
    """`base` with `over` laid on it: mappings merged key by key, any other value replaced."""
    out = dict(base)
    for k, v in over.items():
        out[k] = merged(out[k], v) if isinstance(v, dict) and isinstance(out.get(k), dict) else v
    return out


def flat(d: dict, keys: tuple = ()) -> dict[str, object]:
    """Every leaf of `d` by its dotted key."""
    out = {}
    for k, v in d.items():
        if isinstance(v, dict) and v:
            out.update(flat(v, (*keys, str(k))))
        else:
            out[".".join((*keys, str(k)))] = v
    return out


def read_local(home: str | None) -> dict:
    """The rig's own values: its rig.yaml but rig_home's keys and an exposure (RIG_FIXED_UVC) ({}
    without the file)."""
    if not home:
        return {}
    path = os.path.join(home, LOCAL_FILE)
    doc = read_yaml(path) or {}
    if not isinstance(doc, dict):
        raise RigConfigError(f"{path}: not a mapping")
    return without_fixed_uvc({k: v for k, v in doc.items() if k not in RIG_FILE_KEYS}, path)


def _read_tracked(path: str) -> dict:
    """config.yaml, with turntable.yaml under `turntable:` unless config.yaml has it."""
    raw = read_yaml(os.path.join(path, "config.yaml"))
    if not raw:
        raise RigConfigError(f"{path}/config.yaml is missing or empty")
    if "turntable" not in raw:
        raw["turntable"] = read_yaml(os.path.join(path, "turntable.yaml"))
        if not raw["turntable"]:
            raise RigConfigError(f"{path}/turntable.yaml is missing or empty")
    return raw


@dataclass(frozen=True)
class HardStop:
    stop_center_angle: float
    stop_arm_half_angle: float
    fin_angle: float
    fin_contact_angle: float

    @property
    def arm_sector(self) -> tuple:
        return (self.stop_center_angle - self.stop_arm_half_angle, self.stop_center_angle + self.stop_arm_half_angle)

    @property
    def travel(self) -> float:
        """0° is the fin against the arm; it turns until it meets the arm's other side."""
        return 360.0 - self.fin_angle - 2.0 * self.stop_arm_half_angle

    def validate(self) -> None:
        if self.stop_arm_half_angle <= 0 or self.fin_angle <= 0:
            raise RigConfigError("hard_stop: arm and fin widths must be positive")
        if self.travel <= 0:
            raise RigConfigError(f"hard_stop: fin {self.fin_angle}° + arm {2 * self.stop_arm_half_angle}° leave no travel")
        if abs(self.fin_contact_angle - self.arm_sector[1]) > ANGLE_TOLERANCE_DEG:
            raise RigConfigError(
                f"hard_stop: fin_contact_angle {self.fin_contact_angle}° must meet the arm's edge at {self.arm_sector[1]}°")


@dataclass(frozen=True)
class Stops:
    start: float
    step: float
    count: int
    settle_s: float = 0.5
    home_each_sweep: bool = True

    @property
    def angles(self) -> list[float]:
        return [self.start + i * self.step for i in range(self.count)]


@dataclass
class RigConfig:
    path: str
    hard_stop: HardStop
    travel: float
    stops: Stops
    raw: dict = field(repr=False)
    home: str | None = None         # the rig's own files (rig_home); None: the rig's id is not known
    local: dict = field(default_factory=dict, repr=False)   # rig.yaml's values in force (in raw)
    tracked: dict = field(default_factory=dict, repr=False)  # config.yaml (+ turntable.yaml) as in the repo
    loaded: dict = field(default_factory=dict, repr=False)   # how it was loaded: reload()

    @property
    def version(self) -> str:
        return os.path.basename(os.path.dirname(self.path))

    @property
    def name(self) -> str:
        return os.path.basename(self.path)

    @property
    def cameras(self) -> dict[str, dict]:
        """Every camera's block by name (`cameras:`); the old single `camera:` block is camera "a"."""
        return dict(self.raw.get("cameras") or {DEFAULT_CAMERA: self.raw.get("camera") or {}})

    @property
    def active_cameras(self) -> list[str]:
        """The cameras a sweep grabs (`enabled: false` keeps one configured but unplugged)."""
        return [k for k, c in self.cameras.items() if c.get("enabled", True)]

    def nominal_of(self, cam: str = DEFAULT_CAMERA) -> dict | None:
        """A camera's CAD pose {position, look_at} (rig frame, mm) from its mount, or its nominal_pose if set.
        mount.azimuth (deg, default 0: +x) turns the mount about the axis."""
        c = self.cameras.get(cam) or {}
        if c.get("nominal_pose"):
            return c["nominal_pose"]
        m = c.get("mount")
        if not m:
            return None
        dx, dz = m.get("lens_offset", [0.0, 0.0])
        x, z, tilt = float(m["distance"]) + dx, float(m["height"]) + dz, math.radians(float(m["tilt"]))
        az = float(m.get("azimuth", 0.0))
        if not az:
            return {"position": [round(x, 3), 0.0, round(z, 3)], "look_at": [0.0, 0.0, round(z - x * math.tan(tilt), 3)]}
        a = math.radians(az)
        return {"position": [round(x * math.cos(a), 3), round(x * math.sin(a), 3), round(z, 3)],
                "look_at": [0.0, 0.0, round(z - x * math.tan(tilt), 3)]}

    @property
    def camera_nominal(self) -> dict | None:
        """Camera "a"'s CAD pose (nominal_of)."""
        return self.nominal_of(DEFAULT_CAMERA)

    def camera_azimuth(self, cam: str = DEFAULT_CAMERA) -> float:
        """The camera's CAD azimuth about the axis, deg (0 without a mount)."""
        n = self.nominal_of(cam)
        return float(math.degrees(math.atan2(n["position"][1], n["position"][0]))) if n else 0.0

    @property
    def recalibrate_every_days(self) -> float:
        """How often the rig wants calibrating again (config.yaml `recalibrate_every_days`, days)."""
        return float(self.raw.get("recalibrate_every_days", DEFAULT_RECALIBRATE_DAYS))

    @property
    def hand_study(self) -> dict:
        """The hand run's settings (config.yaml `hand_study`, HAND_STUDY_DEFAULTS): mask_only_max, the
        share of a view's mask the fitted hand does not explain above which the view is flagged (and
        left out of the pose's solve), mask_only_max_camera the cameras with their own; a pose is kept
        while each camera keeps min_views_per_camera good views; mask_only, what a baseline pose still
        flagged does: "abort" the run, or "warn"; the plate's speed and wait after a move
        (plate_speed_deg_s, plate_settle_s: the hand run's own, not the rig sweep's stops.settle_s) and
        the hand's speed (hand_speed_deg_s) through a hand run; baseline_max_px, per side, the baseline
        pose's fit above which the run stops (baseline_max_px())."""
        return {**HAND_STUDY_DEFAULTS, **(self.raw.get("hand_study") or {})}

    def baseline_max_px(self, side: str) -> float:
        """The worst baseline fit (rms px) that may fix a `side` hand's mount for its run: above it the
        hand is taken for mounted wrong (turned 180°, the other side's way) and the run stops. Per side
        (config.yaml hand_study.baseline_max_px), a side it does not name: HAND_STUDY_DEFAULTS'."""
        per = {**HAND_STUDY_DEFAULTS["baseline_max_px"], **(self.hand_study.get("baseline_max_px") or {})}
        return float(per[side])

    @property
    def search(self) -> dict:
        return self.raw["solver"]["search"]

    @classmethod
    def load(cls, name: str = DEFAULT_RIG_NAME, version: str | None = None, path: str | None = None,
             rig_id: str | None = None, uvc: Mapping[str, Mapping] | None = None) -> "RigConfig":
        """The rig's config from the repo, its own files from its folder under ORCA_HOME: that of
        `rig_id`, else of the board turntable.yaml pins. A rig loaded from a folder of its own
        (`path`: a copy for a test, or of a past calibration) keeps its files there. `uvc` {camera:
        {control: value}} goes over config.yaml and rig.yaml for this load only (the full
        calibration's tuned focus before it is saved; an exposure there is ignored, RIG_FIXED_UVC)."""
        # An explicit path is a self-contained rig folder: its calibration files (and rig.yaml) are
        # read and written there, never in ORCA_HOME (tests' copies, estimate.rig_at's past calibrations).
        loaded = {"name": name, "version": version, "path": path, "rig_id": rig_id, "uvc": uvc}
        home = path
        path = path or get_rig_path(name, version)
        tracked = _read_tracked(path)
        home = home or _home_of(tracked, rig_id)
        local = read_local(home)
        where = os.path.join(home or "", LOCAL_FILE)
        check_local(tracked, local, where)
        try:
            raw = merged(tracked, local)
            config = cls._from_raw(path, merged(raw, _staged(raw, uvc)))
        except RigConfigError as e:
            raise RigConfigError(f"{e} (with {where})" if local else str(e)) from e
        config.home, config.local, config.tracked, config.loaded = home, local, copy.deepcopy(tracked), loaded
        return config

    def reload(self) -> "RigConfig":
        """The rig loaded again as it was (its files read again)."""
        return RigConfig.load(**self.loaded) if self.loaded else RigConfig.load(path=self.path)

    @property
    def local_path(self) -> str | None:
        """The rig's rig.yaml (its own values), None without a rig folder."""
        return os.path.join(self.home, LOCAL_FILE) if self.home else None

    def save_local(self, values: dict, tracked: dict | None = None) -> str:
        """Merge `values` (nested as in config.yaml, turntable.yaml under `turntable:`) into this rig's
        rig.yaml, checked (check_local) and validated as the rig would load over `tracked` (default
        the checkout's config.yaml + turntable.yaml; rig_local: git HEAD's); rig_home's keys kept, an
        exposure (RIG_FIXED_UVC) dropped, from the file or from `values`. Returns the file. RigConfigError without a rig id or for a value that does not fit."""
        path = self.own_file(LOCAL_FILE)
        doc = read_yaml(path) or {}
        local = without_fixed_uvc(merged({k: v for k, v in doc.items() if k not in RIG_FILE_KEYS}, values), path)
        tracked = _read_tracked(self.path) if tracked is None else copy.deepcopy(tracked)
        check_local(tracked, local, path)
        try:
            type(self)._from_raw(self.path, merged(tracked, local))
        except RigConfigError as e:
            raise RigConfigError(f"{path}: {e}: nothing written") from e
        os.makedirs(os.path.dirname(path), exist_ok=True)
        write_yaml_atomic(path, {**{k: v for k, v in doc.items() if k in RIG_FILE_KEYS}, **local})
        return path

    @classmethod
    def _from_raw(cls, path: str, raw: dict) -> "RigConfig":
        if raw.get("cameras") and "camera" not in raw:
            raw["camera"] = raw["cameras"][DEFAULT_CAMERA]       # what single-camera readers use
        tower = raw.get("tower", DEFAULT_TOWER)
        if tower != DEFAULT_TOWER:
            seats = (raw.get("towers") or {}).get(tower)
            if seats is None:
                raise RigConfigError(f"{path}/config.yaml: tower {tower!r} is not under towers:")
            raw["calibration_object"] = {**raw["calibration_object"], **seats}
        try:
            table = raw["turntable"]
            arm, fin = table["hard_stop"]["arm"], table["hard_stop"]["fin"]
            hard_stop = HardStop(float(arm["stop_center_angle"]), float(arm["stop_arm_half_angle"]),
                                 float(fin["fin_angle"]), float(fin["fin_contact_angle"]))
            stops = Stops(**table["stops"])
            config = cls(path, hard_stop, float(table["travel"]), stops, raw)
        except (KeyError, TypeError) as exc:
            raise RigConfigError(f"{path}/config.yaml: missing or malformed {exc}") from exc
        config.validate()
        return config

    def validate(self) -> None:
        self.hard_stop.validate()
        if abs(self.travel - self.hard_stop.travel) > ANGLE_TOLERANCE_DEG:
            raise RigConfigError(f"travel {self.travel}° does not match the hard stop's {self.hard_stop.travel}°")
        if self.stops.count < 1 or self.stops.step <= 0:
            raise RigConfigError("stops: count must be >= 1 and step > 0")
        if self.stops.start < 0 or self.stops.angles[-1] > self.travel:
            raise RigConfigError(
                f"stops {self.stops.angles[0]}..{self.stops.angles[-1]}° leave the travel 0..{self.travel}°")
        for where, entry in _search_entries(self.search, "solver.search"):
            bounds, sigmas = _as_list(entry.get("bound")), _as_list(entry.get("sigma"))
            if not bounds or len(bounds) != len(sigmas) or min(bounds + sigmas) <= 0:
                raise RigConfigError(f"{where}: bound and sigma must be positive, one per direction")
        hs = {**HAND_STUDY_DEFAULTS, **self.hand_study}
        if hs["mask_only"] not in MASK_ONLY_MODES:
            raise RigConfigError(f"hand_study.mask_only {hs['mask_only']!r}: one of {', '.join(MASK_ONLY_MODES)}")
        share = lambda v: isinstance(v, (int, float)) and not isinstance(v, bool) and 0 < v <= 1
        if not share(hs["mask_only_max"]):
            raise RigConfigError(f"hand_study.mask_only_max {hs['mask_only_max']!r}: a share in (0, 1]")
        per = hs["mask_only_max_camera"]
        if not isinstance(per, dict) or any(not share(v) for v in per.values()):
            raise RigConfigError(f"hand_study.mask_only_max_camera {per!r}: a share in (0, 1] per camera")
        if not isinstance(hs["min_views_per_camera"], int) or isinstance(hs["min_views_per_camera"], bool) \
                or hs["min_views_per_camera"] < 1:
            raise RigConfigError(f"hand_study.min_views_per_camera {hs['min_views_per_camera']!r}: a whole number >= 1")
        for key, top in HAND_RUN_SPEED_MAX.items():
            v = hs[key]
            if not isinstance(v, (int, float)) or isinstance(v, bool) or not 0 < v <= top:
                raise RigConfigError(f"hand_study.{key} {v!r}: a speed in (0, {top:g}] deg/s")
        v = hs["plate_settle_s"]
        if not isinstance(v, (int, float)) or isinstance(v, bool) or not 0 <= v <= 10:
            raise RigConfigError(f"hand_study.plate_settle_s {v!r}: seconds in [0, 10]")
        v = hs["baseline_max_px"]
        if not isinstance(v, dict) or not set(v) <= {"right", "left"} or any(
                not isinstance(x, (int, float)) or isinstance(x, bool) or not 0 < x <= 50 for x in v.values()):
            raise RigConfigError(f"hand_study.baseline_max_px {v!r}: px in (0, 50] per side (right, left)")
        if DEFAULT_CAMERA not in self.cameras:
            raise RigConfigError(f"cameras: camera {DEFAULT_CAMERA!r} is missing (it holds the gauge)")
        for name, cam in self.cameras.items():
            mount = cam.get("mount") or {}
            where = "camera" if "cameras" not in self.raw else f"cameras.{name}"
            if cam.get("image_up", "+x") not in ("+x", "-x", "+y", "-y"):
                raise RigConfigError(f"{where}.image_up {cam['image_up']!r}: the raw image's direction of the rig's "
                                     "up, one of +x, -x, +y, -y")
            for key, o in (mount.get("options") or {}).items():
                v = float(mount[key])
                k = (v - o["min"]) / o["step"]
                if not o["min"] <= v <= o["max"] or abs(k - round(k)) > 1e-6:
                    raise RigConfigError(f"{where}.mount.{key} {v:g} is not a hole: {o['min']:g}..{o['max']:g} in steps of {o['step']:g}")
        plate_outline(self.raw)                  # a plate.model without an outline fails here, at load

    @property
    def plate_outline(self) -> dict | None:
        """The plate's outline in force (module plate_outline): {radius_mm, z_under_mm} or None."""
        return plate_outline(self.raw)

    def own_file(self, name: str) -> str:
        """Where the rig's file `name` is written: its folder under ORCA_HOME."""
        if self.home is None:
            raise RigConfigError(rig_home.no_id_message())
        return os.path.join(self.home, name)

    def _in_force(self, name: str) -> str:
        """The rig's file `name` to read: its own; until it has one, a file left in the checkout
        (read with a warning, never moved). Installed (no checkout), only its own: a tracked file is
        another rig's."""
        left = os.path.join(self.path, name)
        own = os.path.join(self.home, name) if self.home else None
        if not in_checkout():
            return self.own_file(name)
        if own and (os.path.exists(own) or not os.path.exists(left)):
            return own
        if not os.path.exists(left):
            return self.own_file(name)
        if left not in _warned_left:
            _warned_left.add(left)
            logger.warning("reading the rig's %s from the checkout (%s); it belongs in %s: move it there",
                           name, left, own or "the rig's folder under ORCA_HOME")
        return left

    @property
    def calibration_path(self) -> str:
        return self._in_force(CALIBRATION_FILE)

    @property
    def turntable_calibration_path(self) -> str:
        return self._in_force(TURNTABLE_CALIBRATION_FILE)

    def load_calibration(self) -> dict:
        return read_yaml(self.calibration_path) or {}

    def save_calibration(self, calibration: dict, keep_history: bool = True) -> None:
        """Write the solver's result; the previous run goes to `history`."""
        calibration = dict(calibration)
        if keep_history:
            old = self.load_calibration()
            history = list(old.get("history") or [])
            if old.get("calibrated_at"):
                history.append({k: old.get(k) for k in ("calibrated_at", "lens", "camera", "axis", "tower", "mounting", "stop_angle_corrections", "tile_poses", "fit")}
                               | ({"cameras": old["cameras"]} if "cameras" in old else {}))
            calibration["history"] = history
        path = self.own_file(CALIBRATION_FILE)
        os.makedirs(os.path.dirname(path), exist_ok=True)
        write_yaml_atomic(path, calibration)
