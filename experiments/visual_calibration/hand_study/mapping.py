"""orca_core's linear motor <-> joint map, rebuilt from one calibration run's archived files,
so each run's assumed mapping can be compared offline.

A run archived from orca_core 0.14 on holds ``hand_map.yaml`` (the hand's model and, per joint,
the motor, direction and range in force when it ran, wherever the ranges came from: its
joint_ranges.yaml, its board, the model; see ``hand_map``) and the hand folder's
``calibration.yaml``; an older run holds a full ``config.yaml`` instead. Limits, ratios and the
frame they map onto come from orca_core, as the hand puts them in force at connect (ratios an
older calibration.yaml stored are not read), and an archive whose map orca_core would not give is
refused. The model is put in force for the hand's hardware version as orca_core does at connect
(``OrcaHandConfig.with_hardware_version``: a v2.1 left hand drives its thumb_mcp/thumb_dip the other
way, a v2.1.1 hand takes ``joint_roms_v211``); hand_map.yaml records the version orca-ui had in
force, and for an archive from before that the version is the one whose map is the one the hand
ran. A joint orca_core holds uncalibrated is left out of ``joints_of``, as the hand reads it as None."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import yaml

QUARTER = np.pi / 4
HAND_MAP = "hand_map.yaml"
HAND_FILES = ("calibration.yaml", "joint_ranges.yaml", "setup.yaml")
HARDWARE_VERSION = "hardware_version"     # hand_map.yaml: the version in force (orca-ui's /api/status)


def _read(path: Path) -> dict:
    return (yaml.safe_load(path.read_text()) or {}) if path.exists() else {}


def calibration_in_force(config, calibration: dict) -> tuple[dict, dict, dict]:
    """(motor limits, ratios, joint frame) as an OrcaHand with `config` puts `calibration` in force:
    orca_core's calibration.in_force (a joint whose motor mapping changed loses its limits) and the
    frame of OrcaHand.effective_joint_roms_dict. Motors without limits or a ratio are left out."""
    from orca_core.calibration import FINGERPRINT, in_force, result_from_mapping
    from orca_core.hardware_hand import ROM_FRAME_CENTERED, ROM_FRAME_KEY
    result, _ = in_force(result_from_mapping(calibration, config.motor_ids), calibration.get(FINGERPRINT), config,
                         prefer_config=config.measured_joint_roms_dict)
    limits = {int(m): (float(v[0]), float(v[1])) for m, v in result.motor_limits_dict.items()
              if v and len(v) == 2 and None not in v}
    ratios = {int(m): float(r) for m, r in result.joint_to_motor_ratios_dict.items() if r}
    frame = {j: (float(r[0]), float(r[1])) for j, r in config.joint_roms_dict.items()}
    centered = calibration.get(ROM_FRAME_KEY) == ROM_FRAME_CENTERED
    for j, rom in result.joint_roms_measured_dict.items():
        if j not in frame or j in config.measured_joint_roms_dict:
            continue
        lo, hi = frame[j]
        half = ((rom[1] - rom[0]) - (hi - lo)) / 2.0
        frame[j] = (lo - half, hi + half) if centered else (float(rom[0]), float(rom[1]))
    return limits, ratios, frame


def orca_core_config(model: str, joint_ranges: dict | None = None, hardware_version: int | None = None):
    """orca_core's config of the packaged `model` as a hand of `hardware_version` runs it
    (``with_hardware_version``; None: unknown, the model's own map and ranges), with the hand's
    measured ranges in force."""
    from orca_core.hand_config import OrcaHandConfig
    config = OrcaHandConfig.from_config_path(model_name=model).with_hardware_version(hardware_version)
    return config.with_measured_ranges(joint_ranges) if joint_ranges else config


def stored_in_force(folder: Path, model: str) -> dict:
    """What the hand filed in `folder` has in force, as orca_core picks it per unit (hand_units:
    its files or what its board held when last read, board.bin, whichever was chosen later)."""
    from orca_core import hand_units
    return hand_units.stored_in_force(folder, orca_core_config(model).joint_ids)


def stored_ranges(folder: Path, model: str) -> dict[str, list[float]]:
    """The measured ranges the hand filed in `folder` has in force (`stored_in_force`)."""
    return (stored_in_force(folder, model)["ranges"]["doc"] or {}).get("joint_roms") or {}


def _measured(ran: dict, model) -> dict[str, list[float]]:
    """The joints of a hand_map.yaml whose range is not the one `model` (a config) gives."""
    roms = model.joint_roms_dict
    return {j: [float(v) for v in r["rom"]] for j, r in ran["joints"].items()
            if j in roms and not np.allclose(r["rom"], roms[j], atol=1e-6)}


def _mapped_otherwise(ran: dict, config) -> list[str]:
    """The joints of a hand_map.yaml `config` maps to another motor, direction or range."""
    return [j for j, v in ran["joints"].items()
            if (abs(int(v["motor"])), bool(v["inverted"]))
            != (abs(int(config.joint_to_motor_map[j])), bool(config.joint_inversion_dict.get(j, False)))
            or not np.allclose(v["rom"], config.joint_roms_dict[j], atol=1e-6)]


def ran_in_force(ran: dict) -> tuple:
    """(config, joints it maps otherwise) of a hand_map.yaml: orca_core's model for the hardware
    version the hand ran with and the measured ranges it records in force. The version is the one
    recorded; an archive from before it was recorded is taken at the first of unknown, v2.1, v2.1.1
    whose map is the one the hand ran (the fewest ranges taken as measured first), as orca_core
    put exactly one of them in force. With none matching, the one that maps the fewest joints
    otherwise names them."""
    from orca_core.constants import HARDWARE_VERSION_V21, HARDWARE_VERSION_V211, normalize_hardware_version
    if HARDWARE_VERSION in ran:
        versions = [normalize_hardware_version(ran[HARDWARE_VERSION])]
    else:
        versions = [None, HARDWARE_VERSION_V21, HARDWARE_VERSION_V211]
    found = []
    for version in versions:
        model = orca_core_config(ran["model"], hardware_version=version)
        measured = _measured(ran, model)
        config = model.with_measured_ranges(measured) if measured else model
        off = _mapped_otherwise(ran, config)
        found.append(((len(off), len(measured), len(found)), config, off))
    _, config, off = min(found, key=lambda f: f[0])
    return config, off


def measured_in_force(ran: dict) -> dict[str, list[float]]:
    """The measured ranges a hand_map.yaml records in force: its joints whose range is not the
    model's, as orca_core gives it for the hardware version the hand ran (``ran_in_force``). One
    that records neither a version nor the motors to tell it by is taken at the model's ranges."""
    if HARDWARE_VERSION not in ran and not all({"motor", "inverted"} <= set(v) for v in ran["joints"].values()):
        return _measured(ran, orca_core_config(ran["model"]))
    return dict(ran_in_force(ran)[0].measured_joint_roms_dict)


def same_ranges(a: dict, b: dict) -> bool:
    return set(a) == set(b) and all(np.allclose(a[j], b[j], atol=1e-6) for j in a)


def map_in_force(doc: dict | None, rom: dict) -> "object | None":
    """The joint map (orca_core.joint_map.JointMap) of a joint-ranges document `doc` when its ranges
    are the ones in force (`rom`, joint -> (lo, hi)): a map measured with other ranges is not the
    hand's. None without one."""
    raw = (doc or {}).get("joint_map")
    if not raw:
        return None
    roms = (doc or {}).get("joint_roms") or {}
    if any(j not in rom or not np.allclose(r, rom[j], atol=1e-6) for j, r in roms.items()):
        return None
    from orca_core.joint_map import JointMap, JointMapError
    try:
        return JointMap.from_doc(raw, list(rom))
    except JointMapError:
        return None


class LinearMap:
    """orca_core's motor <-> joint map of one run: each joint's straight line between its range ends
    (to_joint, to_motor), and, where the hand had a joint map in force (its archived joint_ranges.yaml,
    the ranges matching), the angles orca_core read through it (joints_of; `joint_map`)."""

    joint_map = None

    def __init__(self, run_dir: Path):
        run_dir = Path(run_dir)
        try:
            self._init(run_dir)
        finally:
            if hasattr(self, "rom"):
                self.joint_map = map_in_force(_read(run_dir / "joint_ranges.yaml"), self.rom)

    def _init(self, run_dir: Path):
        cal = _read(run_dir / "calibration.yaml")
        if (run_dir / HAND_MAP).exists():
            ran = _read(run_dir / HAND_MAP)
            config, off = ran_in_force(ran)
            if off:
                from orca_core.constants import normalize_hardware_version
                version = (f" at hardware version {normalize_hardware_version(ran[HARDWARE_VERSION])}"
                           if HARDWARE_VERSION in ran else " at any hardware version")
                raise ValueError(f"{run_dir}: orca_core's {ran['model']} with the ranges in force{version} maps "
                                 f"{', '.join(off)} otherwise than the hand ran")
            self._in_force(cal, config, list(ran["joints"]))
            return
        cfg = _read(run_dir / "config.yaml")
        if "joint_roms" not in cfg:
            raise ValueError(f"{run_dir} holds no {HAND_MAP} and no complete config.yaml: "
                             f"archive the run from the hand's folder (night.py archive_hand)")
        from orca_core.calibration import _derive_joint_to_motor_ratios
        self.limits = {int(k): tuple(map(float, v)) for k, v in (cal.get("motor_limits") or {}).items()
                       if v and len(v) == 2 and None not in v}
        self.joints = list(cfg["joint_ids"])
        self.motor = {j: abs(int(m)) for j, m in cfg["joint_to_motor_map"].items()}
        self.inverted = {j: int(m) < 0 for j, m in cfg["joint_to_motor_map"].items()}
        self.rom = {j: tuple(map(float, r)) for j, r in cfg["joint_roms"].items()}
        self.ratio = {m: r for m, r in _derive_joint_to_motor_ratios(cal.get("motor_limits") or {}, self.motor,
                                                                     self.rom).items() if r}

    @classmethod
    def of_hand(cls, folder: Path, model: str, hardware_version: int | None = None) -> LinearMap:
        """The map a hand of `model` and `hardware_version` filed in `folder` runs with: the
        calibration and the ranges in force."""
        self = cls.__new__(cls)
        folder = Path(folder)
        held = stored_in_force(folder, model)
        self._in_force(held["motor"]["doc"] or {},
                       orca_core_config(model, (held["ranges"]["doc"] or {}).get("joint_roms") or {},
                                        hardware_version))
        self.joint_map = map_in_force(held["ranges"]["doc"], self.rom)
        return self

    def _in_force(self, cal: dict, config, joints: list[str] | None = None) -> None:
        self.limits, self.ratio, frame = calibration_in_force(config, cal)
        self.joints = joints or list(config.joint_ids)
        self.motor = {j: abs(int(config.joint_to_motor_map[j])) for j in self.joints}
        self.inverted = {j: bool(config.joint_inversion_dict.get(j, False)) for j in self.joints}
        self.rom = {j: frame[j] for j in self.joints}

    def calibrated(self, j: str) -> bool:
        return self.motor[j] in self.limits and self.motor[j] in self.ratio

    def unwrap(self, j: str, m: float) -> float:
        lo, hi = self.limits[self.motor[j]]
        while m > hi + QUARTER:
            m -= 2 * np.pi
        while m < lo - QUARTER:
            m += 2 * np.pi
        return m

    def to_joint(self, j: str, m: float) -> float:
        mid = self.motor[j]
        if not self.calibrated(j):
            raise ValueError(f"{j} (motor {mid}) is not calibrated")
        d = (self.unwrap(j, m) - self.limits[mid][0]) / self.ratio[mid]
        lo, hi = self.rom[j]
        return hi - d if self.inverted[j] else lo + d

    def to_motor(self, j: str, q: float) -> float:
        mid = self.motor[j]
        lo, hi = self.rom[j]
        return self.limits[mid][0] + ((hi - q) if self.inverted[j] else (q - lo)) * self.ratio[mid]

    def share(self, j: str, m: float) -> float:
        """Motor position `m` as joint `j`'s share of its calibrated travel, oriented like the joint."""
        lo, hi = self.limits[self.motor[j]]
        t = (self.unwrap(j, m) - lo) / (hi - lo)
        return 1.0 - t if self.inverted[j] else t

    def joints_of(self, motor_ids, motor_pos) -> dict[str, float]:
        pos = dict(zip(motor_ids, motor_pos))
        out = {j: self.to_joint(j, pos[self.motor[j]]) for j in self.joints if self.calibrated(j)}
        if self.joint_map is not None:
            shares = {j: self.share(j, pos[self.motor[j]]) for j in out}
            out.update({j: q for j, q in self.joint_map.angles_of(shares).items() if j in out})
        return out


def hand_map(info: dict, status: dict | None = None) -> dict:
    """``hand_map.yaml`` from orca-ui's ``/api/hand/info``: the connected hand's id, folder, model
    and, per joint, its motor, direction and range in force (measured ranges included); with its
    ``/api/status``, the hardware version in force (None: unknown to orca_core, the model's map)."""
    hand = info.get("hand") or {}
    version = {HARDWARE_VERSION: status[HARDWARE_VERSION]} if status and HARDWARE_VERSION in status else {}
    return {"hand": hand.get("id"), "folder": hand.get("folder"), "model": info.get("model_name"), **version,
            "joint_ranges": (hand.get("joint_ranges") or {}).get("source", "model"),
            "joints": {j["id"]: {"motor": int(j["motor_id"]), "inverted": bool(j["inverted"]),
                                 "rom": [float(v) for v in j["rom"]]} for j in info["joints"]}}
