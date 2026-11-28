"""Where a camera rig keeps its own files on this computer::

    <ORCA_HOME>/rigs/<rig id>/              (default ~/.orca, orca_core.hand_store.orca_home)
      rig.yaml                          the board's USB serial, for a board with a rig ID (id,
                                        usb_serial); every other key: this rig's own values over
                                        config.yaml (rig_config), e.g. the camera controls the full
                                        rig calibration tuned (rig_config.save_rig_local_uvc)
      calibration.yaml                  the solver's lens, camera, axis and tower (steps 1a, 1b)
      turntable_calibration.yaml        the motor calibration
      sessions/<id>/                    the photo sessions of the rig steps (orca-ui)
      runs/<hand id>/<YYYYMMDD-HHMMSS>/   one hand measured on the rig (hand_study)

The rig id is the rig board's identity serial when that is a rig ID (``rig-...``), else the
board's USB serial. The rig's static config (``config.yaml``, ``turntable.yaml``) stays in
the repo (rig_config); what is this rig's own lies over it from its rig.yaml.
"""
from __future__ import annotations

import logging
import re
from pathlib import Path

from orca_core.hand_store import orca_home
from orca_core.utils.utils import read_yaml, write_yaml_atomic

logger = logging.getLogger(__name__)

RIGS_DIR = "rigs"
RIG_FILE = "rig.yaml"
RIG_FILE_KEYS = ("id", "usb_serial")    # rig.yaml's record of the board; its other keys are rig_config's
_ID_RE = re.compile(r"^[0-9A-Za-z._-]{1,128}$")


class RigIdError(ValueError):
    pass


def no_id_message() -> str:
    """Why a rig has no id and what gives it one (rig_id, rig_config.RigConfig.own_file)."""
    return ("the rig has no id: connect the rig in orca-ui once, or pin its board in its rig.yaml "
            f"({rigs_root() / '<its USB serial>' / RIG_FILE}: turntable: board: usb_serial: <its USB serial>)")


def is_rig_identity(serial) -> bool:
    """The identity serial of a board provisioned as a rig (``rig-<n>``)."""
    return isinstance(serial, str) and serial.lower().startswith("rig")


def rigs_root() -> Path:
    return orca_home() / RIGS_DIR


def rig_dir(rig_id: str) -> Path:
    """The folder of the rig filed under ``rig_id`` (not created)."""
    if not isinstance(rig_id, str) or not _ID_RE.match(rig_id) or not any(c.isalnum() for c in rig_id):
        raise RigIdError(f"{rig_id!r} cannot be a rig id: 1-128 characters of [0-9A-Za-z._-]")
    return rigs_root() / rig_id


def _filed_under(usb_serial: str) -> str | None:
    """The rig whose rig.yaml names this board's USB serial (board_serials)."""
    for path in sorted(rigs_root().glob(f"*/{RIG_FILE}")):
        if usb_serial in board_serials(read_yaml(path) or {}):
            return path.parent.name
    return None


def rig_id(usb_serial: str | None = None, identity: str | None = None) -> str:
    """The rig's id: its board's rig ID; else the rig whose rig.yaml names this USB serial (a board
    with a rig ID, seen before); else the USB serial itself. A board given a rig ID no rig is filed
    under yet, whose USB serial is filed under another id, stays that rig's: one rig's files never
    split into two folders."""
    filed = _filed_under(usb_serial) if usb_serial else None
    if is_rig_identity(identity):
        if rig_dir(str(identity)).is_dir() or not filed or filed == identity:
            return str(identity)
        logger.warning("the rig board says rig ID %s, but its USB serial is filed under rig %s: that rig is used",
                       identity, filed)
        return filed
    if not usb_serial:
        raise RigIdError(no_id_message())
    return filed or str(usb_serial)


def board_serials(doc: dict) -> set:
    """The rig board's USB serials a rig.yaml names: its own, and its turntable.board's."""
    over = (((doc.get("turntable") or {}).get("board") or {}) if isinstance(doc.get("turntable"), dict) else {}).get("usb_serial")
    return {s for s in (doc.get("usb_serial"), over) if s and isinstance(s, str)}


def local_rig_id() -> str | None:
    """The rig this computer has a rig.yaml for, when it has exactly one (None: none, or several:
    then the rig is named, or found from the board turntable.yaml pins)."""
    found = [p.parent.name for p in sorted(rigs_root().glob(f"*/{RIG_FILE}"))]
    return found[0] if len(found) == 1 else None


def remember(usb_serial: str | None, identity: str | None) -> str:
    """The id of a rig board seen now. A board with a rig ID gets its USB serial recorded in its
    folder, so the rig is found from that USB serial, when pinned, as well."""
    rid = rig_id(usb_serial, identity)
    if is_rig_identity(identity) and usb_serial:
        path = rig_dir(rid) / RIG_FILE
        doc = read_yaml(path) or {}
        if usb_serial not in board_serials(doc):
            path.parent.mkdir(parents=True, exist_ok=True)
            write_yaml_atomic(path, {**doc, "id": rid, "usb_serial": usb_serial})     # its other keys kept
    return rid
