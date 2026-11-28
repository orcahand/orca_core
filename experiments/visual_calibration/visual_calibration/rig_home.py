"""Where a camera rig keeps its own files on this computer::

    <ORCA_HOME>/rigs/<rig id>/              (default ~/.orca, orca_core.hand_store.orca_home)
      rig.yaml                          the board's USB serial, for a board with a rig ID (id,
                                        usb_serial), and the ids the rig was filed under before
                                        (formerly, `migrate`); every other key: this rig's own
                                        values over config.yaml (rig_config), e.g. the camera
                                        controls the full rig calibration tuned (rig_config.save_rig_local_uvc)
      calibration.yaml                  the solver's lens, camera, axis and tower (steps 1a, 1b)
      turntable_calibration.yaml        the motor calibration
      sessions/<id>/                    the photo sessions of the rig steps (orca-ui)
      runs/<hand id>/<YYYYMMDD-HHMMSS>/   one hand measured on the rig (hand_study)

The rig id is the rig board's identity serial when that is a rig ID (``rig-...``), else the
board's USB serial. A rig filed under its USB serial moves to its rig ID with `migrate`; its old id
keeps naming it (run.yaml files, a hand's joint ranges name the rig they were measured on). The
rig's static config (``config.yaml``, ``turntable.yaml``) stays in the repo (rig_config); what is
this rig's own lies over it from its rig.yaml.

    python -m visual_calibration.rig_home show [--usb-serial S] [--identity ID] [--rig-id ID]
    python -m visual_calibration.rig_home migrate OLD_ID NEW_ID [--usb-serial S] [--dry-run]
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
RIG_FILE_KEYS = ("id", "usb_serial", "formerly")    # rig.yaml's record of the board; its other keys are rig_config's
RUN_FILE = "run.yaml"                   # hand_study.paths.RUN_FILE: a run's record, `ended` once it ended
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


def _checked(rig_id) -> str:
    if not isinstance(rig_id, str) or not _ID_RE.match(rig_id) or not any(c.isalnum() for c in rig_id):
        raise RigIdError(f"{rig_id!r} cannot be a rig id: 1-128 characters of [0-9A-Za-z._-]")
    return rig_id


def _rig_files() -> list[Path]:
    return sorted(rigs_root().glob(f"*/{RIG_FILE}"))


def _doc(path: Path) -> dict:
    """A rig.yaml read to find a rig by; one that does not parse names nothing (rig_config refuses it)."""
    try:
        doc = read_yaml(path) or {}
    except (OSError, yaml.YAMLError) as e:
        logger.warning("%s: %s", path, e)
        return {}
    return doc if isinstance(doc, dict) else {}


def former_ids(doc: dict) -> list[str]:
    """The ids a rig.yaml says its rig was filed under before (`migrate`)."""
    f = doc.get("formerly") or []
    return [str(x) for x in (f if isinstance(f, list) else [f])]


def rig_dir(rig_id: str) -> Path:
    """The folder of the rig filed under ``rig_id`` (not created): the rig that was filed under it
    before, when one says so in its rig.yaml (`formerly`), else its own."""
    _checked(rig_id)
    claims = [p.parent for p in _rig_files()
              if p.parent.name != rig_id and rig_id in former_ids(_doc(p))]
    if len(claims) > 1:
        raise RigIdError(f"rig id {rig_id} is the former id of several rigs ({', '.join(c.name for c in claims)}): "
                         f"keep it in one rig.yaml's formerly")
    return claims[0] if claims else rigs_root() / rig_id


def _filed_under(usb_serial: str) -> str | None:
    """The rig whose rig.yaml names this board's USB serial (board_serials)."""
    for path in _rig_files():
        if usb_serial in board_serials(_doc(path)):
            return path.parent.name
    return None


def rig_id(usb_serial: str | None = None, identity: str | None = None) -> str:
    """The rig's id: its board's rig ID (the rig it was migrated to, when it is a former id); else
    the rig whose rig.yaml names this USB serial (a board with a rig ID, seen before); else the USB
    serial itself. A board given a rig ID no rig is filed under yet, whose USB serial is filed under
    another id, stays that rig's until it is migrated: one rig's files never split into two folders."""
    filed = _filed_under(usb_serial) if usb_serial else None
    if is_rig_identity(identity):
        home = rig_dir(str(identity))
        if home.is_dir() or not filed or filed == home.name:
            return home.name
        logger.warning("the rig board says rig ID %s, but its USB serial is filed under rig %s: that rig is used "
                       "until it is migrated (python -m visual_calibration.rig_home migrate %s %s)",
                       identity, filed, filed, identity)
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
    found = [p.parent.name for p in _rig_files()]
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


def _alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
    except (ProcessLookupError, ValueError, TypeError):
        return False
    except PermissionError:
        return True
    return True


def unfinished_runs(folder: Path) -> list[dict]:
    """The rig's hand runs that have not ended (run.yaml has no `ended`): running, or stopped
    without an end and resumable from their own absolute paths. `alive`: its runner still runs."""
    out = []
    for f in sorted(Path(folder).glob(f"runs/*/*/{RUN_FILE}")):
        info = read_yaml(f) or {}
        if "ended" not in info:
            pid = info.get("runner_pid")
            out.append({"run": str(f.parent), "runner_pid": pid, "alive": pid is not None and _alive(pid)})
    return out


def describe() -> list[dict]:
    """Every rig folder here: its rig.yaml's record of the board (id, USB serials, former ids), its
    files, how many sessions and runs it holds."""
    out = []
    root = rigs_root()
    for d in sorted(p for p in root.iterdir() if p.is_dir()) if root.is_dir() else []:
        doc = read_yaml(d / RIG_FILE) or {}
        out.append({"folder": d.name, "rig_yaml": (d / RIG_FILE).is_file(), "id": doc.get("id"),
                    "usb_serials": sorted(board_serials(doc)), "formerly": former_ids(doc),
                    "files": sorted(p.name for p in d.iterdir() if p.is_file()),
                    "sessions": sum(1 for p in d.glob("sessions/*") if p.is_dir()),
                    "runs": sum(1 for _ in d.glob(f"runs/*/*/{RUN_FILE}"))})
    return out


def _with_record(text: str, doc: dict, record: dict) -> str:
    """rig.yaml's text with `record` (rig_home's keys) set: put in front of the file, its comments and
    layout kept, when it has none of them yet; else the whole file written again."""
    if not any(k in doc for k in record):
        head = yaml.safe_dump(record, sort_keys=False, default_flow_style=False)
        new = head + ("\n" + text if text else "")
        if (yaml.safe_load(new) or {}) == {**doc, **record}:
            return new
    return yaml.safe_dump({**doc, **record}, sort_keys=False, default_flow_style=False)


def migrate(old_id: str, new_id: str, usb_serial: str | None = None, allow_unfinished: bool = False,
            dry_run: bool = False) -> dict:
    """Move the rig filed under `old_id` (its folder: calibrations, sessions, runs) to `new_id`, its
    board's rig ID, in one rename. Its rig.yaml then records the board (id, usb_serial) and `old_id`
    (formerly), so every record that names the old id (run.yaml, a hand's joint ranges) still finds
    the rig; the rig.yaml as it was is kept beside it (rig.yaml.before-<new_id>.<time>).

    Refused (RigIdError, nothing changed) unless `old_id` is a folder of its own and `new_id` names no
    rig yet, the board's USB serial is known (`usb_serial`, else the one its rig.yaml names) and no
    run of the rig is still running; a run that stopped without an end is resumable only from the old
    folder's paths, so one refuses too unless `allow_unfinished`. The result is checked as the rig is
    found (rig_dir, rig_id); when that fails the rename is undone."""
    src, dst = rigs_root() / _checked(old_id), rigs_root() / _checked(new_id)
    if old_id == new_id:
        raise RigIdError("the rig already has that id")
    if src.is_symlink() or not src.is_dir():
        raise RigIdError(f"no rig folder {src}")
    if dst.exists() or dst.is_symlink():
        raise RigIdError(f"{dst} exists: a rig is filed under {new_id} already")
    for rid in (old_id, new_id):
        if rig_dir(rid) not in (src, rigs_root() / rid):
            raise RigIdError(f"{rid} is the former id of rig {rig_dir(rid).name}")
    path = src / RIG_FILE
    text = path.read_text(encoding="utf-8") if path.is_file() else ""
    doc = read_yaml(path) or {}
    serials = board_serials(doc)
    if usb_serial is None:
        if len(serials) != 1:
            raise RigIdError(f"{path} names {'no' if not serials else 'several'} board USB serials "
                             f"({', '.join(sorted(serials))}): give the board's (usb_serial)")
        usb_serial = next(iter(serials))
    elif serials and usb_serial not in serials:
        raise RigIdError(f"{path} names board {', '.join(sorted(serials))}, not {usb_serial}")
    if other := next((p.parent.name for p in _rig_files()
                      if p.parent != src and usb_serial in board_serials(_doc(p))), None):
        raise RigIdError(f"rig {other} names board {usb_serial} too: one board, one rig folder")
    runs = unfinished_runs(src)
    if alive := [r["run"] for r in runs if r["alive"]]:
        raise RigIdError(f"a run of the rig is still running: {', '.join(alive)}")
    if runs and not allow_unfinished:
        raise RigIdError(f"{len(runs)} run(s) of the rig did not end (resumable from {src} only): "
                         f"{', '.join(Path(r['run']).name for r in runs)}; let them end, or allow_unfinished")
    stamp = datetime.now(timezone.utc).astimezone()
    backup = dst / f"{RIG_FILE}.before-{new_id}.{stamp:%Y%m%dT%H%M%S}"
    formerly = [f for f in [*former_ids(doc), old_id] if f != new_id]
    record = {"id": new_id, "usb_serial": usb_serial, "formerly": list(dict.fromkeys(formerly))}
    plan = {"from": str(src), "to": str(dst), **record, "unfinished_runs": runs,
            "backup": str(backup) if text else None, "dry_run": dry_run}
    if dry_run:
        return plan
    os.rename(src, dst)
    tmp = dst / f".{RIG_FILE}.{os.getpid()}.tmp"
    try:
        if text:
            backup.write_text(text, encoding="utf-8")
        new = _with_record(text, doc, record)
        tmp.write_text(new, encoding="utf-8")
        os.replace(tmp, dst / RIG_FILE)
        found = {"rig_dir(old)": rig_dir(old_id), "rig_dir(new)": rig_dir(new_id), "by USB serial": rigs_root() / rig_id(usb_serial)}
        if is_rig_identity(new_id):
            found["by rig ID"] = rigs_root() / rig_id(usb_serial, new_id)
        if wrong := {k: str(v) for k, v in found.items() if v != dst}:
            raise RigIdError(f"after the move the rig is not found at {dst}: {wrong}")
    except BaseException:
        if text:
            (dst / RIG_FILE).write_text(text, encoding="utf-8")
        else:
            (dst / RIG_FILE).unlink(missing_ok=True)
        backup.unlink(missing_ok=True)
        tmp.unlink(missing_ok=True)
        os.rename(dst, src)
        raise
    logger.info("rig %s moved to %s: %s", old_id, new_id, dst)
    return {**plan, "migrated_at": stamp.isoformat(timespec="seconds")}


def _show(a) -> dict:
    out: dict = {"orca_home": str(orca_home()), "rigs": describe(), "local_rig_id": local_rig_id()}
    try:
        if a.usb_serial or a.identity:
            out["rig_id"] = rig_id(a.usb_serial, a.identity)
        if a.rig_id:
            out["rig_dir"] = str(rig_dir(a.rig_id))
    except RigIdError as e:
        out["error"] = str(e)
    return out


def main(argv=None) -> int:
    p = argparse.ArgumentParser(prog="python -m visual_calibration.rig_home", description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("show", help="the rig folders here, and which rig a board or an id finds")
    s.add_argument("--usb-serial")
    s.add_argument("--identity", help="the board's identity serial (ORCA_INFO SN)")
    s.add_argument("--rig-id", help="an id to resolve to its folder (rig_dir)")
    m = sub.add_parser("migrate", help="move the rig filed under OLD_ID to NEW_ID (its board's rig ID)")
    m.add_argument("old_id")
    m.add_argument("new_id")
    m.add_argument("--usb-serial", help="the rig board's USB serial (default: the one its rig.yaml names)")
    m.add_argument("--allow-unfinished", action="store_true",
                   help="move it although runs did not end (they cannot be resumed afterwards)")
    m.add_argument("--dry-run", action="store_true", help="check and say what would move, change nothing")
    a = p.parse_args(argv)
    try:
        out = _show(a) if a.cmd == "show" else migrate(a.old_id, a.new_id, a.usb_serial, a.allow_unfinished, a.dry_run)
    except RigIdError as e:
        print(f"refused: {e}", file=sys.stderr)
        return 1
    print(json.dumps(out, indent=1, default=str))
    return 1 if "error" in out else 0


if __name__ == "__main__":
    raise SystemExit(main())
