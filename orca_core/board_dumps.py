# ==============================================================================
# Copyright (c) 2025 ORCA
#
# This file is part of ORCA and is licensed under the MIT License.
# You may use, copy, modify, and distribute this file under the terms of the MIT License.
# See the LICENSE file at the root of this repository for full license information.
# ==============================================================================

"""Keep a record of every write of a hand's board: the store as the board held it
just before, as it was sent, and as the board serves it just after, byte for byte,
with where the write came from and how it ended.

One folder per write, in the hand's folder (:mod:`orca_core.board_push` makes it)::

    <hand folder>/archive/board_writes/<UTC stamp>/
        record.json   what this module records (below); written when the write starts
                      to read the board, again just before the firmware tool runs (so
                      a record left "running" with ``tool.started_at`` says the board
                      may have been written), after the tool, and at the end
        before.bin    the store the board held, as read off it before the write
        written.bin   the store sent to the firmware tool
        after.bin     the store the board serves after the write, as read back off it

A ``.bin`` that is missing is explained in ``record.json`` (the board held no store,
it could not be read, the write was refused before it was sent, ...).

``record.json``: ``schema``, ``kind`` ("board_write"), ``state`` ("running" until the
write ends, then "done"), ``started_at``/``ended_at`` (UTC), ``host``, ``pid``,
``boot_id`` (Linux), ``hand`` (id, the board id it connected with, the port),
``source`` (the caller's: who wrote and why: the rig run, the operation, ...),
``request`` (what was asked: replace_newer, which ranges file and its sha256, ...),
``code`` (``ORCA_RIG_CODE``, ``ORCA_RIG_UI``, ``ORCA_RIG_FIRMWARE`` when set, the
``ORCA_RIG_DEPLOYED`` file's lines, the folder orca_core was imported from, the tool),
``before``/``written``/``after`` (each store's sequence, length, CRC, sha256, file,
and a short decoded summary), ``tool`` (its return code and the end of its output),
``outcome`` (written, the reason, the sequence, whether the board serves what was
sent) and ``dump_errors``.

Nothing here may stop or fail a write: every step catches its own errors and records
them in ``dump_errors`` instead, and the board is read only where the write reads it
anyway (:mod:`orca_core.board_push`). The provenance lives here, never on the board.
"""

from __future__ import annotations

import functools
import hashlib
import json
import logging
import os
import socket
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any, Mapping, Optional

from . import board_store
from .utils.utils import write_bytes_atomic, write_text_atomic

logger = logging.getLogger(__name__)

SECTION = "board_writes"         # <hand folder>/archive/<SECTION>/<stamp>/
RECORD = "record.json"
BEFORE, WRITTEN, AFTER = "before.bin", "written.bin", "after.bin"
SCHEMA = 1
KIND = "board_write"
# The environment that names the deployed code (the Pi's launcher sets them from ~/rig/DEPLOYED).
CODE_ENV = ("ORCA_RIG_CODE", "ORCA_RIG_UI", "ORCA_RIG_FIRMWARE")
DEPLOYED_ENV = "ORCA_RIG_DEPLOYED"
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
TOOL_OUTPUT_LINES = 40           # the end of the firmware tool's stdout and stderr kept


def utc_now() -> datetime:
    return datetime.now(timezone.utc)


def _iso(t: datetime) -> str:
    return t.strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z"


def stamp(t: datetime) -> str:
    """The folder name of a write started at ``t``: ``20261204T183012Z``."""
    return t.strftime("%Y%m%dT%H%M%SZ")


def folder_of(hand_dir: os.PathLike | str) -> Path:
    """Where the writes of the hand whose folder is ``hand_dir`` are kept."""
    from .hand_store import ARCHIVE_DIR
    return Path(hand_dir) / ARCHIVE_DIR / SECTION


def sha256_of(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def _tail(text: Optional[str]) -> Optional[list]:
    if not text:
        return None
    return text.rstrip("\n").splitlines()[-TOOL_OUTPUT_LINES:]


def _boot_id() -> Optional[str]:
    try:
        return BOOT_ID.read_text().strip() or None
    except OSError:
        return None


def _deployed() -> Optional[dict]:
    """The ``KEY=value`` lines of the file ``ORCA_RIG_DEPLOYED`` names (deploy.sh writes it)."""
    path = os.environ.get(DEPLOYED_ENV)
    if not path:
        return None
    try:
        lines = Path(path).read_text().splitlines()
    except OSError as exc:
        return {"file": path, "error": f"{type(exc).__name__}: {exc}"}
    out = {"file": path}
    for line in lines:
        key, sep, value = line.partition("=")
        if sep and key.strip() and not key.lstrip().startswith("#"):
            out[key.strip()] = value.strip()
    return out


def git_head(folder: os.PathLike | str) -> Optional[str]:
    """The commit checked out in the git checkout holding ``folder`` (a worktree too), read
    from its files: no git process. None when it is no checkout, or the commit is not found."""
    try:
        here = Path(folder).resolve()
        for top in (here, *here.parents):
            dot = top / ".git"
            if dot.exists():
                break
        else:
            return None
        gitdir = dot
        if dot.is_file():                       # a worktree: "gitdir: <path>"
            gitdir = Path(dot.read_text().split(":", 1)[1].strip())
            if not gitdir.is_absolute():
                gitdir = (top / gitdir).resolve()
        common = gitdir
        if (gitdir / "commondir").is_file():
            common = (gitdir / (gitdir / "commondir").read_text().strip()).resolve()
        head = (gitdir / "HEAD").read_text().strip()
        if not head.startswith("ref:"):
            return head or None
        ref = head.split(":", 1)[1].strip()
        for base in (gitdir, common):
            if (base / ref).is_file():
                return (base / ref).read_text().strip() or None
        packed = common / "packed-refs"
        if packed.is_file():
            for line in packed.read_text().splitlines():
                sha, _, name = line.partition(" ")
                if name.strip() == ref:
                    return sha
    except Exception:
        return None
    return None


def code_versions(tool: Optional[os.PathLike | str] = None) -> dict:
    """The code that wrote: the deployed commits (when the environment names them), the
    folder this orca_core was imported from and its checkout's commit (local changes are
    not seen), and the firmware tool run, with its checkout's commit."""
    from . import __file__ as package_file
    out: dict = {k: os.environ[k] for k in CODE_ENV if os.environ.get(k)}
    deployed = _deployed()
    if deployed:
        out["deployed"] = deployed
    core = Path(package_file).resolve().parent
    out["orca_core_path"] = str(core)
    out["orca_core_checkout_commit"] = git_head(core)
    if tool is not None:
        out["firmware_tool"] = str(tool)
        out["firmware_checkout_commit"] = git_head(Path(tool).parent)
    return out


def plain(value: Any) -> Any:
    """``value`` as JSON holds it (anything else as its text); what cannot be, says why."""
    try:
        return json.loads(json.dumps(value, default=str))
    except Exception as exc:
        return {"unrecorded": f"{type(exc).__name__}: {exc}"}


def describe_store(raw: bytes) -> dict:
    """Length, CRC, sha256, and a short decoded summary of the store ``raw``."""
    out = {"length": len(raw), "crc": "%04X" % board_store.crc16(raw), "sha256": sha256_of(raw)}
    try:
        store = board_store.unpack(raw)
    except Exception as exc:
        out["decoded"] = {"error": f"{type(exc).__name__}: {exc}"}
        return out
    ranges = store.joint_ranges or {}
    calibration = store.calibration or {}
    out["sequence"] = store.sequence
    out["decoded"] = {
        "serial": store.identity.serial, "side": store.identity.side,
        "hw_version": store.identity.hw_version, "config": store.identity.config,
        "calibrated_at": calibration.get("calibrated_at"),
        "calibration_sequence": calibration.get("sequence"),
        "ranges_measured_at": ranges.get("measured_at"),
        "ranges_source": ranges.get("source"),
        "ranges_joints": sorted(ranges.get("joint_roms") or {}),
        "joint_map": bool(ranges.get("joint_map")),
        "units": store.units,
        "unknown_section_types": sorted({raw_section.type_code for raw_section in store.unknown_sections}),
    }
    return out


def _soft(method):
    """Run a step of the record; an error is logged and recorded, never raised."""
    @functools.wraps(method)
    def wrapped(self, *args, **kwargs):
        try:
            return method(self, *args, **kwargs)
        except Exception as exc:
            self.error(method.__name__, exc)
            return None
    return wrapped


class BoardWriteDump:
    """The record of one board write, kept as it goes on. Never raises.

    Made in memory (nothing is written) until :meth:`start`, which the write calls
    once it reads the board; a write refused before that leaves nothing.
    """

    def __init__(self, hand_id: Optional[str], hand_dir: Optional[os.PathLike | str] = None,
                 source: Optional[Mapping[str, Any]] = None):
        self.hand_id = hand_id
        self.folder: Optional[Path] = None
        self.started = False
        self.record: dict = {"schema": SCHEMA, "kind": KIND, "state": "running"}
        self.notes: dict = {}
        self.errors: list = []
        try:
            self.hand_dir = Path(hand_dir) if hand_dir else None
        except Exception as exc:
            self.hand_dir = None
            self.error("hand folder", exc)
        try:
            self.source = plain(dict(source or {}))
        except Exception as exc:
            self.source = {"unrecorded": f"{type(exc).__name__}: {exc}"}

    # ---- helpers -------------------------------------------------------------------

    def error(self, step: str, exc: BaseException) -> None:
        """Record that ``step`` of the record failed with ``exc`` (logged, never raised)."""
        text = f"{step}: {type(exc).__name__}: {exc}"
        self.errors.append(text)
        logger.warning("board write record (%s): %s", self.folder or self.hand_id, text)
        logger.debug("%s", "".join(traceback.format_exception(type(exc), exc, exc.__traceback__)))

    def _save(self) -> None:
        if self.folder is None:
            return
        self.record["dump_errors"] = list(self.errors)
        write_text_atomic(self.folder / RECORD,
                          json.dumps(self.record, indent=2, sort_keys=False, default=str) + "\n")

    def _keep(self, name: str, raw: bytes) -> Optional[str]:
        """Write ``raw`` as ``name`` in the folder; its name, or None when it could not be."""
        if self.folder is None:
            return None
        try:
            write_bytes_atomic(self.folder / name, raw)
        except Exception as exc:
            self.error(f"keep {name}", exc)
            return None
        return name

    def _make_folder(self, at: datetime) -> Path:
        hand_dir = self.hand_dir
        if hand_dir is None:
            from . import hand_store
            hand_dir = hand_store.hand_dir(self.hand_id)
            if not hand_dir.is_dir():
                # Never a hand folder of its own: one would be taken for a hand this computer knows.
                raise FileNotFoundError(f"hand {self.hand_id} has no folder on this computer ({hand_dir})")
        parent = folder_of(hand_dir)
        parent.mkdir(parents=True, exist_ok=True)
        base = stamp(at)
        for index in range(1, 1000):
            candidate = parent / (base if index == 1 else f"{base}-{index:03d}")
            try:
                candidate.mkdir()
            except FileExistsError:
                continue
            return candidate
        raise FileExistsError(f"too many board writes stamped {base} in {parent}")

    # ---- the steps of a write ----------------------------------------------------------

    def note(self, key: str, value: Any) -> None:
        """Something about what was asked for, kept under ``request`` (e.g. which ranges file)."""
        self.notes[key] = plain(value)

    @_soft
    def start(self, port: Optional[str], board_id: Optional[str], tool=None) -> None:
        """The write reads the board now: make the folder and the first record."""
        if self.started:
            return
        self.started = True
        at = utc_now()
        self.folder = self._make_folder(at)
        self.record.update({
            "started_at": _iso(at), "ended_at": None,
            "host": socket.gethostname(), "pid": os.getpid(), "boot_id": _boot_id(),
            "hand": {"id": self.hand_id, "board_id": board_id, "port": port,
                     "folder": str(self.hand_dir) if self.hand_dir else None},
            "source": self.source,
            "request": self.notes,
            "code": plain(code_versions(tool)),
            "before": None, "written": None, "tool": None, "after": None, "outcome": None,
        })
        self._save()

    @_soft
    def before(self, held=None, error: Optional[str] = None, keep: bool = True,
               why_not_kept: Optional[str] = None, save: bool = True) -> None:
        """What the board held before the write (``held``: board_push.BoardContents), or why it
        is not known. ``save`` False: ``record.json`` is saved by the next step (the write's own, just
        before the tool runs), one file write fewer between the board's check and the tool; the store
        it held is kept now, so a write that dies in the tool still leaves it."""
        out: dict = {}
        if error is not None:
            out["error"] = error
        if held is not None:
            meta = getattr(held, "metadata", None)
            raw = getattr(held, "raw", None)
            out["board_answers_as"] = held.board_id
            if not keep:                        # another board: nothing of it but who it says it is
                out["file"] = None
                out["not_kept"] = why_not_kept
                self.record["before"] = out
                self._save()
                return
            out.update({"serial": held.identity.serial, "side": held.identity.side,
                        "board_sequence": held.sequence})
            if meta is not None:
                out["board_reported"] = {"slot": meta.slot, "sequence": meta.sequence,
                                         "length": meta.length, "crc": "%04X" % meta.crc}
            if raw is not None:
                out.update(describe_store(raw))
                out["file"] = self._keep(BEFORE, raw)
            elif meta is None:
                out["file"] = None
                out["holds"] = "nothing: the board said it holds no store"
            else:
                out["file"] = None
                out["unreadable"] = getattr(held, "read_error", None) or "the store could not be read"
        self.record["before"] = plain(out)
        if save:
            self._save()

    @_soft
    def written(self, blob: bytes, command=None, **what: Any) -> None:
        """The store about to be sent to the firmware tool, what it carries, and the tool
        about to run (``command``): saved now, so a record left ``running`` with the tool
        started says the board may have been written."""
        out = describe_store(blob)
        out["file"] = self._keep(WRITTEN, blob)
        out.update(plain(what))
        self.record["written"] = plain(out)
        if command is not None:
            self.record["tool"] = {"command": [str(c) for c in command], "started_at": _iso(utc_now()),
                                   "returncode": None}
        self._save()

    @_soft
    def tool(self, command=None, returncode=None, stdout=None, stderr=None,
             error: Optional[str] = None) -> None:
        """How the firmware tool ran."""
        started = (self.record.get("tool") or {}).get("started_at")
        self.record["tool"] = plain({"command": [str(c) for c in command] if command else None,
                                     "started_at": started, "ended_at": _iso(utc_now()),
                                     "returncode": returncode, "stdout_tail": _tail(stdout),
                                     "stderr_tail": _tail(stderr), "error": error})
        self._save()

    @_soft
    def after(self, read_back=None, error: Optional[str] = None,
              not_read: Optional[str] = None) -> None:
        """What the board serves after the write (``read_back``: board_push.ReadBack), or why it is not known."""
        out: dict = {}
        if not_read is not None:
            out["not_read"] = not_read
        if error is not None:
            out["error"] = error
        if read_back is not None:
            meta = read_back.metadata
            out["serves_written"] = read_back.served
            out["board_reported"] = (None if meta is None else
                                     {"slot": meta.slot, "sequence": meta.sequence,
                                      "length": meta.length, "crc": "%04X" % meta.crc})
            if read_back.raw is not None:
                out.update(describe_store(read_back.raw))
                out["file"] = self._keep(AFTER, read_back.raw)
                if getattr(read_back, "differs", False):
                    out["differs_from_written"] = ("its CRC and length matched what was sent, but the bytes "
                                                   "read back differ: not served")
            else:
                out["file"] = None
                if read_back.error:
                    out["read_error"] = read_back.error
                elif not read_back.served:
                    out["not_read_in_full"] = ("the board does not serve the store just sent, so only what it "
                                               "reported is kept (board_reported)")
                else:
                    out["not_read_in_full"] = "the board reported a store with nothing to read (no length or chunk)"
        self.record["after"] = plain(out)
        self._save()

    def finish(self, result):
        """The write ended with ``result`` (board_push.PushResult): seal the record, and return
        ``result`` with ``dump`` naming the folder (None when it could not be made) and
        ``dump_errors`` (what could not be recorded). Unchanged when the write never read the board."""
        if not self.started:
            return result
        try:
            after = self.record.get("after") or {}
            self.record["outcome"] = plain({
                "written": bool(result.written), "reason": result.reason or None,
                "sequence": result.sequence, "size": result.size,
                "newer_on_board": result.newer_on_board,
                "serves_written": after.get("serves_written"),
            })
            self.record["ended_at"] = _iso(utc_now())
            self.record["state"] = "done"
            self._save()
        except Exception as exc:
            self.error("finish", exc)
            try:
                self._save()
            except Exception:
                pass
        import dataclasses
        try:
            return dataclasses.replace(result, dump=str(self.folder) if self.folder else None,
                                       dump_errors=tuple(self.errors))
        except Exception:
            return result
