"""Where a camera rig keeps its own files on this computer::

    <ORCA_HOME>/rigs/<folder>/              (default ~/.orca, orca_core.hand_store.orca_home)
      rig.yaml                          the rig's id and its board's USB serial (id, usb_serial);
                                        every other key: this rig's own values over config.yaml
                                        (rig_config), e.g. the camera controls the full rig
                                        calibration tuned (rig_config.save_rig_local_uvc)
      calibration.yaml                  the solver's lens, camera, axis and tower (steps 1a, 1b)
      turntable_calibration.yaml        the motor calibration
      sessions/<id>/                    the photo sessions of the rig steps (orca-ui)
      runs/<hand id>/<YYYYMMDD-HHMMSS>/   one hand measured on the rig (hand_study)

The rig id is the rig board's identity serial when that is a rig ID (``rig-...``), else the
board's USB serial. A rig's folder is named by its id when it is made; a rig filed under its USB
serial before its board got a rig ID keeps that folder and takes the ID in place: `adopt_id`
records it in the folder's rig.yaml (``id``), and `rig_dir` finds the folder by it. The rig's
static config (``config.yaml``, ``turntable.yaml``) stays in the repo (rig_config); what is this
rig's own lies over it from its rig.yaml.

    python -m visual_calibration.rig_home show [--usb-serial S] [--identity ID] [--rig-id ID]
    python -m visual_calibration.rig_home adopt-id FOLDER RIG_ID [--usb-serial S] [--dry-run]
"""
from __future__ import annotations

import argparse
import json
import logging
import os
import re
import sys
from datetime import datetime, timezone
from pathlib import Path

import yaml

from orca_core.hand_store import orca_home
from orca_core.utils.utils import read_yaml, write_yaml_atomic

logger = logging.getLogger(__name__)

RIGS_DIR = "rigs"
RIG_FILE = "rig.yaml"
RIG_FILE_KEYS = ("id", "usb_serial")    # rig.yaml's record of the board; its other keys are rig_config's
_ID_RE = re.compile(r"^[0-9A-Za-z._-]{1,128}$")


class RigIdError(ValueError):
    pass


class RigConflictError(ValueError):
    """The rig folders here contradict each other (a rig.yaml that does not parse, one id for two
    folders, a rig ID another board has): fixed by hand, never guessed. Not a RigIdError, so no
    caller takes it for "no id" and falls back to another rig."""


def no_id_message() -> str:
    """Why a rig has no id and what gives it one (rig_id, rig_config.RigConfig.own_file)."""
    return ("the rig has no id: connect the rig in orca-ui once, or pin its board in its rig.yaml "
            f"({rigs_root() / '<its USB serial>' / RIG_FILE}: turntable: board: usb_serial: <its USB serial>)")


def is_rig_identity(serial) -> bool:
    """The identity serial of a board provisioned as a rig (``rig-<n>``)."""
    return isinstance(serial, str) and serial.lower().startswith("rig")


def rigs_root() -> Path:
    return orca_home() / RIGS_DIR


def _checked(rig_id) -> str:
    if not isinstance(rig_id, str) or not _ID_RE.match(rig_id) or not any(c.isalnum() for c in rig_id):
        raise RigIdError(f"{rig_id!r} cannot be a rig id: 1-128 characters of [0-9A-Za-z._-]")
    return rig_id


def _rig_files() -> list[Path]:
    return sorted(rigs_root().glob(f"*/{RIG_FILE}"))


def _doc(path: Path) -> dict:
    """A rig.yaml read to find a rig by ({} when there is none); RigConflictError when it does not parse."""
    try:
        doc = read_yaml(path) or {}
    except (OSError, yaml.YAMLError) as e:
        raise RigConflictError(f"{path} is no readable YAML, so no rig is found by it: fix it ({e})") from e
    if not isinstance(doc, dict):
        raise RigConflictError(f"{path} is no mapping, so no rig is found by it: fix it")
    return doc


def _claims(rig_id: str) -> list[Path]:
    """The folders not named `rig_id` whose rig.yaml records it as their id."""
    return [p.parent for p in _rig_files() if _doc(p).get("id") == rig_id and p.parent.name != rig_id]   # every one read


def rig_dir(rig_id: str) -> Path:
    """The folder of the rig `rig_id` (not created): the one whose rig.yaml records that id
    (`adopt_id`), else the one named by it."""
    own = rigs_root() / _checked(rig_id)
    claims = _claims(rig_id)
    if len(claims) > 1 or (claims and own.is_dir()):
        names = [c.name for c in claims] + ([own.name] if own.is_dir() else [])
        raise RigConflictError(f"rig id {rig_id} names several rig folders ({', '.join(names)}): keep one")
    return claims[0] if claims else own


def _id_of(folder: Path) -> str:
    """A rig folder's id: the one its rig.yaml records, when that finds this folder; else its name."""
    rid = _doc(folder / RIG_FILE).get("id")
    if isinstance(rid, str) and _ID_RE.match(rid) and rig_dir(rid) == folder:
        return rid
    return folder.name


def _filed_under(usb_serial: str) -> Path | None:
    """This board's rig folder: the one whose rig.yaml names its USB serial (board_serials), else
    the one named by it."""
    for path in _rig_files():
        if usb_serial in board_serials(_doc(path)):
            return path.parent
    named = rigs_root() / usb_serial
    return named if _ID_RE.match(usb_serial) and named.is_dir() else None


def rig_id(usb_serial: str | None = None, identity: str | None = None) -> str:
    """The rig's id: its board's rig ID; else the id of the rig this USB serial is filed under (a
    board with a rig ID, seen before, or a rig filed under the USB serial itself); else the USB
    serial. A board given a rig ID no rig has yet, whose USB serial is filed under a rig already,
    stays that rig's until the rig takes the ID (`adopt_id`): one rig's files never split in two.
    RigConflictError for a rig ID whose rig names other boards: one ID, one rig."""
    filed = _filed_under(usb_serial) if usb_serial else None
    if is_rig_identity(identity):
        home = rig_dir(str(identity))
        if home.is_dir():
            boards = board_serials(_doc(home / RIG_FILE))
            if usb_serial and boards and usb_serial not in boards:
                raise RigConflictError(
                    f"board {usb_serial} says rig ID {identity}, but rig folder {home.name} is board "
                    f"{', '.join(sorted(boards))}'s: give this board its own rig ID, or, for a board that "
                    f"replaces that one, put its USB serial in {home / RIG_FILE} (usb_serial, turntable.board.usb_serial)")
            return str(identity)
        if filed is None:
            return str(identity)
        logger.warning("the rig board says rig ID %s, but its USB serial is filed under rig folder %s: that rig is "
                       "used until it takes the ID (python -m visual_calibration.rig_home adopt-id %s %s)",
                       identity, filed.name, filed.name, identity)
        return _id_of(filed)
    if not usb_serial:
        raise RigIdError(no_id_message())
    return _id_of(filed) if filed else str(usb_serial)


def board_serials(doc: dict) -> set:
    """The rig board's USB serials a rig.yaml names: its own, and its turntable.board's."""
    over = (((doc.get("turntable") or {}).get("board") or {}) if isinstance(doc.get("turntable"), dict) else {}).get("usb_serial")
    return {s for s in (doc.get("usb_serial"), over) if s and isinstance(s, str)}


def local_rig_id() -> str | None:
    """The rig this computer has a rig.yaml for, when it has exactly one (None: none, or several:
    then the rig is named, or found from the board turntable.yaml pins)."""
    found = [p.parent.name for p in _rig_files()]
    return found[0] if len(found) == 1 else None


def remember(usb_serial: str | None, identity: str | None) -> str:
    """The id of a rig board seen now. A board with a rig ID gets its USB serial recorded in its
    rig's folder when that names no board yet, so the rig is found from that USB serial, when
    pinned, as well; another board's is never replaced (rig_id refuses it)."""
    rid = rig_id(usb_serial, identity)
    if is_rig_identity(identity) and usb_serial and rid == identity:
        path = rig_dir(rid) / RIG_FILE
        doc = _doc(path)
        if not board_serials(doc):
            path.parent.mkdir(parents=True, exist_ok=True)
            write_yaml_atomic(path, {**doc, "id": rid, "usb_serial": usb_serial})     # its other keys kept
    return rid


def describe() -> list[dict]:
    """Every rig folder here: its id, its rig.yaml's record of the board, its files, how many
    sessions and runs it holds."""
    out = []
    root = rigs_root()
    for d in sorted(p for p in root.iterdir() if p.is_dir()) if root.is_dir() else []:
        row = {"folder": d.name, "rig_yaml": (d / RIG_FILE).is_file()}
        try:
            row.update(id=_id_of(d), usb_serials=sorted(board_serials(_doc(d / RIG_FILE))))
        except RigConflictError as e:
            row.update(id=None, error=str(e))
        out.append({**row, "files": sorted(p.name for p in d.iterdir() if p.is_file()),
                    "sessions": sum(1 for p in d.glob("sessions/*") if p.is_dir()),
                    "runs": sum(1 for _ in d.glob("runs/*/*/run.yaml"))})
    return out


def _with_record(text: str, doc: dict, record: dict) -> str:
    """rig.yaml's text with `record` (rig_home's keys) set, its comments and layout kept: a key the
    file has on one top-level line is replaced there, the others go in front (after a leading
    ``---``). When that does not read back as the file with the record, the whole file is written."""
    lines, head = text.splitlines(keepends=True), []
    for k, v in record.items():
        if k in doc and doc[k] == v:
            continue
        line = yaml.safe_dump({k: v}, default_flow_style=False, width=1000)
        at = [i for i, l in enumerate(lines) if re.match(rf"{re.escape(k)}\s*:", l)]
        if k in doc and len(at) == 1 and not isinstance(doc[k], (dict, list)):
            lines[at[0]] = line
        else:
            head.append(line)
    body = [i for i, l in enumerate(lines) if l.strip() and not l.lstrip().startswith("#")]
    start = body[0] + 1 if body and lines[body[0]].strip() == "---" else 0
    new = "".join(lines[:start] + head + (["\n"] if head and lines[start:] else []) + lines[start:])
    try:
        if (yaml.safe_load(new) or {}) == {**doc, **record}:
            return new
    except yaml.YAMLError:
        pass
    return yaml.safe_dump({**doc, **record}, sort_keys=False, default_flow_style=False)


def tombstone_text(rig_id: str, folder: str) -> str:
    return (f"not a rig folder: rig {rig_id} is filed under {folder} (its rig.yaml's id). This file keeps "
            f"code that does not read that id from starting an empty rigs/{rig_id}/ beside it.\n")


def _is_tombstone(path: Path, rig_id: str, folder: str) -> bool:
    try:
        return path.is_file() and not path.is_symlink() and path.read_text(encoding="utf-8") == tombstone_text(rig_id, folder)
    except OSError:
        return False


def _lay_tombstone(path: Path, rig_id: str, folder: str) -> bool:
    """`path` made a file naming the rig's folder (True), unless it is that file already (False)."""
    if _is_tombstone(path, rig_id, folder):
        return False
    _write_atomic(path, tombstone_text(rig_id, folder))
    return True


def _write_atomic(path: Path, text: str) -> None:
    """`path` holds `text` whole, or stays as it was: a temp file beside it, on disk, renamed over it."""
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    fd = os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o644)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(text)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, path)
    except BaseException:
        tmp.unlink(missing_ok=True)
        raise
    d = os.open(path.parent, os.O_RDONLY)
    try:
        os.fsync(d)
    finally:
        os.close(d)


def adopt_id(folder_id: str, new_id: str, usb_serial: str | None = None, dry_run: bool = False) -> dict:
    """Give the rig in folder `folder_id` its board's rig ID `new_id` in place: its rig.yaml records
    ``id: new_id`` and the board's ``usb_serial`` (written atomically, comments kept; the file as it
    was is kept beside it, rig.yaml.before-<new_id>.<time>). Nothing moves: every path and record
    that names the folder stays valid, and `rig_dir(new_id)` finds it. ``rigs/<new_id>`` is made a
    file (`tombstone_text`), so code that does not read the id fails there (NotADirectoryError)
    instead of starting an empty rig folder of that name.

    Refused (RigIdError or RigConflictError, nothing changed) unless `new_id` is a rig ID no other rig has (no folder
    named by it, no other rig.yaml recording it), the folder has no other id, and the board is
    known: the one USB serial its rig.yaml names (`usb_serial` must be it, when given), or, for a
    rig.yaml that names none, `usb_serial` given and equal to the folder's name. No other rig may
    name the board. The result is checked as the console finds the rig; if that fails, rig.yaml is
    put back."""
    folder = rigs_root() / _checked(folder_id)
    if not is_rig_identity(_checked(new_id)):
        raise RigIdError(f"{new_id} is no rig ID (rig-<n>)")
    if folder.is_symlink() or not folder.is_dir():
        raise RigIdError(f"no rig folder {folder}")
    own = rigs_root() / new_id
    if own != folder and (own.exists() or own.is_symlink()) and not _is_tombstone(own, new_id, folder.name):
        raise RigIdError(f"{own} exists: a rig is filed under {new_id} already")
    if taken := [c.name for c in _claims(new_id) if c != folder]:
        raise RigIdError(f"rig folder {', '.join(taken)} has the id {new_id} already")
    path = folder / RIG_FILE
    text = path.read_text(encoding="utf-8") if path.is_file() else ""
    try:
        doc = yaml.safe_load(text) or {}
    except yaml.YAMLError as e:
        raise RigIdError(f"{path} is no readable YAML: {e}") from e
    if not isinstance(doc, dict):
        raise RigIdError(f"{path} is no mapping")
    if doc.get("id") not in (None, folder.name, new_id):
        raise RigIdError(f"{path} records the id {doc['id']} already")
    serials = board_serials(doc)
    if serials:
        if usb_serial is None and len(serials) > 1:
            raise RigIdError(f"{path} names several boards ({', '.join(sorted(serials))}): give the rig board's usb_serial")
        usb_serial = usb_serial or next(iter(serials))
        if usb_serial not in serials:
            raise RigIdError(f"{path} names board {', '.join(sorted(serials))}, not {usb_serial}")
    elif usb_serial != folder.name:
        raise RigIdError(f"{path} names no board: give its USB serial (usb_serial), which must be the folder's "
                         f"name {folder.name}" + (f", not {usb_serial}" if usb_serial else ""))
    if other := next((p.parent.name for p in _rig_files()
                      if p.parent != folder and usb_serial in board_serials(_doc(p))), None):
        raise RigIdError(f"rig folder {other} names board {usb_serial} too: one board, one rig")
    record = {"id": new_id, "usb_serial": usb_serial}
    stamp = datetime.now(timezone.utc).astimezone()
    backup = folder / f"{RIG_FILE}.before-{new_id}.{stamp:%Y%m%dT%H%M%S}"
    plan = {"folder": str(folder), **record, "rig_yaml": str(path), "backup": str(backup) if text else None,
            "tombstone": str(own) if own != folder else None, "dry_run": dry_run}
    if all(doc.get(k) == v for k, v in record.items()):
        if own != folder and not dry_run:
            _lay_tombstone(own, new_id, folder.name)
        return {**plan, "backup": None, "unchanged": True}
    new = _with_record(text, doc, record)
    if dry_run:
        return {**plan, "new_rig_yaml": new}
    if text:
        _write_atomic(backup, text)
    laid = False
    try:
        _write_atomic(path, new)
        laid = own != folder and _lay_tombstone(own, new_id, folder.name)
        from visual_calibration.rig_config import RigConfig
        found = {"rig_dir(new id)": rig_dir(new_id), "rig_dir(folder)": rig_dir(folder.name),
                 "by USB serial": rig_dir(rig_id(usb_serial)),
                 "by USB serial and rig ID": rig_dir(rig_id(usb_serial, new_id)),
                 "RigConfig.load(new id)": Path(RigConfig.load(rig_id=new_id).home or "-")}
        if wrong := {k: str(v) for k, v in found.items() if v != folder}:
            raise RigIdError(f"with the id recorded the rig is not found at {folder}: {wrong}")
    except BaseException:
        if text:
            _write_atomic(path, text)
        else:
            path.unlink(missing_ok=True)
        backup.unlink(missing_ok=True)
        if laid:
            own.unlink(missing_ok=True)
        raise
    logger.info("rig folder %s has the id %s", folder.name, new_id)
    return {**plan, "adopted_at": stamp.isoformat(timespec="seconds")}


def _show(a) -> dict:
    root = rigs_root()
    out: dict = {"orca_home": str(orca_home()), "rigs": describe(), "local_rig_id": local_rig_id(),
                 "tombstones": sorted(p.name for p in root.iterdir() if p.is_file()) if root.is_dir() else []}
    try:
        if a.usb_serial or a.identity:
            out["rig_id"] = rig_id(a.usb_serial, a.identity)
            out["rig_dir_of_rig_id"] = str(rig_dir(out["rig_id"]))
        if a.rig_id:
            out["rig_dir"] = str(rig_dir(a.rig_id))
    except (RigIdError, RigConflictError) as e:
        out["error"] = str(e)
    return out


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="python -m visual_calibration.rig_home", description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("show", help="the rig folders here, and which rig a board or an id finds")
    s.add_argument("--usb-serial")
    s.add_argument("--identity", help="the board's identity serial (ORCA_INFO SN)")
    s.add_argument("--rig-id", help="an id to resolve to its folder (rig_dir)")
    m = sub.add_parser("adopt-id", help="record its board's rig ID in the rig folder FOLDER (nothing moves)")
    m.add_argument("folder")
    m.add_argument("rig_id")
    m.add_argument("--usb-serial", help="the rig board's USB serial (default: the one its rig.yaml names)")
    m.add_argument("--dry-run", action="store_true", help="check and show the new rig.yaml, change nothing")
    a = p.parse_args(argv)
    try:
        out = _show(a) if a.cmd == "show" else adopt_id(a.folder, a.rig_id, a.usb_serial, a.dry_run)
    except (RigIdError, RigConflictError) as e:
        print(f"refused: {e}", file=sys.stderr)
        return 1
    print(json.dumps(out, indent=1, default=str))
    return 1 if "error" in out else 0


if __name__ == "__main__":
    raise SystemExit(main())
