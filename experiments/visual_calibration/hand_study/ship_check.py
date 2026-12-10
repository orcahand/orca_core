"""Shipping check: is everything a hand must ship with on its board, and in its records, there and
consistent? The assemblers run it after the hand's measuring run on the camera rig. It prints
SHIPPING READY, or NOT READY with what is missing and what to do.

    python -m hand_study.ship_check --dump FILE    [--hand-dir DIR] [--orca-home DIR] [--runs DIR]...
    python -m hand_study.ship_check --port PORT    --expect-bid BID
    python -m hand_study.ship_check --console [URL]                       # on the Pi: ~/rig/bin/ship-check

Where the board is read:
- ``--dump``: a store dump (cal_store.py's or boardid.py's ``<BID>.bin``), for offline checks;
- ``--port``: the hand's board on that port, read-only (``ORCA_INFO?``, ``ORCA_CAL?``), opened
  exclusively so a port another program holds is refused, never shared;
- ``--console``: the running rig console's read-only GET endpoints, and the copy of the store it read
  from the board at connect or after its write (``board.bin`` in the hand's folder). Run it where the
  console runs (refused elsewhere): the hand's files and runs are there. While the console holds the
  port, this is the way; it is refused while the console runs an operation, the chain or a hand run.

The console also runs it itself at the end of its measuring chain, in its own process
(``read_connected`` then ``evaluate``), and shows the result on the end page: the same rules.

It never writes a board, never connects or disconnects the console's hand, and never scans ports.
With ``--expect-bid`` it refuses any other board (exit 2); the board id must also be one the hand's
hand.yaml has seen. It reads files plainly, never through readers that repair or move them.

What it checks (Diego, 4 Dec: the board carries runtime data only, identity, motor calibration,
ranges and map; provenance and QA stay in the rig's records):
1. identity: serial, side, hardware version, firmware 4 or later (the store);
2. the store reads, its CRC is valid, its calibrated flag is set;
3. the motor calibration (sections 4, 5, 8, 14, 15) is there and is the hand's calibration.yaml, from a
   calibration that finished, all of which the board can hold;
4. sections 16 and 18 hold ranges and a map, both what one rig run staged;
5. that run is the hand's newest successful measurement (none newer still running), measured with the
   board's motor calibration, and its newest check ran with that run's map in force and passes
   today's rules (scoring.rejudge; not ``differs``, not failed). Diego must look first (HOLD) when:
   - the measurement or its check passed with a warning (unless ``--accept-warning``);
   - any check of the hand set it aside (a commanded error over 4.9 deg or a motor error over 3.5 deg:
     scoring.SET_ASIDE), or two of its maps failed their checks for the map one after another
     (start_from.FAILED_IN_A_ROW_SET_ASIDE): a re-measure does not lift it (every chain run calibrates the
     motors again), only Diego does (``--accept-set-aside RUN``: the check, or the newest map of the run
     of failures, which lifts the whole run);
   - the run was measured from a map whose check failed for its map, directly or through others, or is
     in the lineage of one (hand_study.start_from's rule for a re-measure's start, 4 Dec);
6. sections it does not know (19 and up) are listed, never failed.

Exit 0: SHIPPING READY; 1: NOT READY; 2: refused (another board, or no board to read).
"""

from __future__ import annotations

import argparse
import functools
import json
import math
import re
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Mapping, Optional

from orca_core import board_store, hand_store
from orca_core.calibration_store import IN_PROGRESS
from orca_core.constants import normalize_hardware_version
from orca_core.utils.utils import read_yaml

from hand_study import paths, run_hand, scoring, start_from

FIRST_STORE_FIRMWARE = 4          # the first board firmware that keeps a calibration store
DEFAULT_CONSOLE = "http://127.0.0.1:5001"
CONSOLE_TIMEOUT_S = 10.0
BOARD_ID = re.compile(r"^[0-9A-Fa-f]{16}$")
FRESH = ("connect", "written")    # the console's board_source when it read the board this session
INFO_ATTEMPTS = 3

OK, FAIL, HOLD, INFO = "ok", "fail", "hold", "info"
MARKS = {OK: "ok  ", FAIL: "FAIL", HOLD: "HOLD", INFO: "info"}

# The motor calibration's keys (store sections 4-9, 14, 15 and the header flags) and the ones a
# shipped hand must have.
MOTOR_KEYS = ("motor_limits", "motor_travel_measured", "joint_encoder_calibration", "joint_roms_measured",
              "drive_current_measured", "rom_frame", "sequence", "calibrated_at", "fingerprint",
              "calibrated", "wrist_calibrated")
MOTOR_LABELS = {"motor_limits": "motor limits", "motor_travel_measured": "travel", "joint_encoder_calibration":
                "encoder anchors", "joint_roms_measured": "measured ROMs", "drive_current_measured": "drive currents",
                "rom_frame": "ROM frame", "sequence": "stamp", "calibrated_at": "date", "fingerprint": "fingerprints",
                "calibrated": "calibrated flag", "wrist_calibrated": "wrist flag"}
BY_ENTRY = ("motor_limits", "motor_travel_measured", "joint_encoder_calibration", "joint_roms_measured",
            "drive_current_measured", "fingerprint")      # mappings by motor or joint; the others are single values
REQUIRED_MOTOR = {"motor_limits": "motor limits (section 4)", "motor_travel_measured": "travel (section 5)",
                  "drive_current_measured": "drive currents (section 8)", "sequence": "calibration stamp (section 14)",
                  "fingerprint": "joint fingerprints (section 15)"}

TELL_DIEGO = "Tell Diego."


class Refused(Exception):
    """Nothing is checked: the board is another than the one expected, or none could be read."""


@dataclass
class Item:
    state: str        # OK, FAIL, HOLD (Diego must look first) or INFO (never decides)
    title: str
    says: str
    todo: str = ""


@dataclass
class Reading:
    """What was read, and from where. ``answer``: what the board (port) or the console said about it."""

    source: str                         # "dump", "port" or "console"
    where: str
    blob: Optional[bytes] = None
    why_no_store: Optional[str] = None
    board_id: Optional[str] = None
    board_id_from: str = "board"                    # "board", or where it was taken from instead
    firmware: Optional[int] = None
    answer: dict = field(default_factory=dict)      # serial, side, hw, config as the board or console said
    hand_id: Optional[str] = None                   # the console's hand, or the hand folder's a board.bin is in
    hand_dir: Optional[str] = None                  # that hand's folder
    problems: list = field(default_factory=list)    # where the console's view and the store copy disagree


@dataclass
class Report:
    reading: Reading
    hand_id: Optional[str]
    items: list

    @property
    def ready(self) -> bool:
        return all(i.state in (OK, INFO) for i in self.items)

    def text(self) -> str:
        r = self.reading
        board = (f" (board {r.board_id}" + ("" if r.board_id_from == "board" else f", from {r.board_id_from}") + ")"
                 if r.board_id else "")
        lines = [f"Shipping check for hand {self.hand_id or '(unknown)'}{board}, read from {r.where}", ""]
        for i in self.items:
            lines.append(f"  {MARKS[i.state]}  {i.title}: {i.says}")
        lines.append("")
        if self.ready:
            lines.append("SHIPPING READY")
            return "\n".join(lines)
        lines += ["NOT READY", "What is missing, and what to do:"]
        todo = [i for i in self.items if i.state in (FAIL, HOLD)]
        for n, i in enumerate(todo, 1):
            lines.append(f"  {n}. {i.title}: {i.says}")
            if i.todo:
                lines.append(f"     To do: {i.todo}")
        return "\n".join(lines)

    @property
    def verdict(self) -> str:
        """"ready"; "hold" when nothing is missing but Diego must look first (HOLD lines only); else "not_ready"."""
        if self.ready:
            return "ready"
        return "hold" if all(i.state in (OK, INFO, HOLD) for i in self.items) else "not_ready"

    def as_dict(self) -> dict:
        r = self.reading
        return {"ready": self.ready, "verdict": self.verdict, "hand": self.hand_id, "board_id": r.board_id,
                "board_id_from": r.board_id_from, "source": r.source,
                "where": r.where, "items": [asdict(i) for i in self.items]}


# ---- reading the board ------------------------------------------------------------------------------


def _valid_expect(expect_bid: Optional[str]) -> None:
    if expect_bid is not None and not BOARD_ID.match(expect_bid):
        raise Refused(f"--expect-bid {expect_bid!r} is not a board id (16 hex digits): nothing was checked")


def _expect(expect_bid: Optional[str], board_id: Optional[str], where: str) -> None:
    _valid_expect(expect_bid)
    if expect_bid is not None and (board_id or "").upper() != expect_bid.upper():
        raise Refused(f"{where} is board {board_id or '(board id not known)'}, not {expect_bid.upper()}: "
                      "nothing was checked")


def read_dump(path: str, expect_bid: Optional[str] = None) -> Reading:
    """A store dump. Its board id is its file name when that is one (``<BID>.bin``); a hand folder's
    ``board.bin`` is that hand's, with the board id its hand.yaml recorded (when only one)."""
    p = Path(path)
    stem = p.stem.upper()
    board_id = stem if BOARD_ID.match(stem) else None
    board_id_from = "its file name"
    hand_id = hand_dir = None
    if p.name == hand_store.BOARD_STORE_FILE and (p.parent / hand_store.HAND_FILE).is_file():
        hand = _yaml(p.parent / hand_store.HAND_FILE) or {}
        hand_id, hand_dir = hand.get("id"), str(p.parent)
        board_id, board_id_from = _only_board(hand), "the hand's hand.yaml"
    _expect(expect_bid, board_id, f"the dump {p.name}")
    try:
        blob = p.read_bytes()
    except OSError as exc:
        raise Refused(f"the dump {path} cannot be read ({exc})") from exc
    return Reading("dump", f"the dump {path}", blob=blob, board_id=board_id, board_id_from=board_id_from,
                   hand_id=hand_id, hand_dir=hand_dir)


def _seen_boards(hand: Mapping) -> list:
    seen = (hand.get("aliases") or {}).get("board_id")
    return [str(b).upper() for b in seen] if isinstance(seen, list) else []


def _only_board(hand: Mapping) -> Optional[str]:
    seen = _seen_boards(hand)
    return seen[0] if len(seen) == 1 else None


def read_port(port: str, expect_bid: Optional[str] = None, open_link: Optional[Callable] = None) -> Reading:
    """The board on ``port``, read-only: who it is (``ORCA_INFO?``), then, only when it is the
    expected board, its store (``ORCA_CAL?``). The port is opened exclusively: one another program
    holds (the console) is refused."""
    from orca_core import board_store_link
    from orca_core.constants import ORCA_ID_PROBE_BAUDRATE
    from orca_core.hardware.sensing.serial_discovery import probe_orca_info_over_link

    _valid_expect(expect_bid)

    def default_open():
        import serial
        return serial.Serial(port, baudrate=ORCA_ID_PROBE_BAUDRATE, timeout=0.2, exclusive=True)
    try:
        link = (open_link or default_open)()
    except Exception as exc:
        raise Refused(f"{port} could not be opened ({exc}); while the console holds the hand, use "
                      "--console") from exc
    with link:
        info = None
        for _ in range(INFO_ATTEMPTS):
            info = probe_orca_info_over_link(link)
            if info is not None:
                break
        if info is None:
            raise Refused(f"the board on {port} did not say who it is (ORCA_INFO?): nothing was checked")
        board_id = info.board_id.upper() if info.board_id else None
        _expect(expect_bid, board_id, f"the board on {port}")
        reading = Reading("port", f"the board on {port}", board_id=board_id, firmware=info.fw_version,
                          answer={"serial": info.serial, "side": info.side, "hw": info.hw_version,
                                  "config": info.config})
        answered, meta = board_store_link.query_metadata(link)
        if not answered:
            reading.why_no_store = ("the board did not answer ORCA_CAL?" + (
                f" (firmware {info.fw_version} keeps no store)" if info.fw_version is not None
                and info.fw_version < FIRST_STORE_FIRMWARE else ": try again; if it stays silent, tell Diego"))
        elif meta is None:
            reading.why_no_store = "the board says it holds no calibration store"
        else:
            try:
                reading.blob = board_store_link.read_store_over_link(link, meta)
            except OSError as exc:
                reading.why_no_store = str(exc)
            if reading.blob is None and reading.why_no_store is None:
                reading.why_no_store = "the board says its store is empty"
    return reading


def http_get(base: str) -> Callable[[str], Any]:
    """A GET on the console at ``base``: the decoded JSON, or ``OSError``."""
    import urllib.error
    import urllib.request

    opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))   # the console is never behind a proxy

    def get(path: str) -> Any:
        try:
            with opener.open(base.rstrip("/") + path, timeout=CONSOLE_TIMEOUT_S) as reply:
                return json.loads(reply.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            raise OSError(f"GET {path} answered {exc.code}") from exc
        except (urllib.error.URLError, ValueError) as exc:
            raise OSError(f"GET {path} failed ({exc})") from exc
    return get


def _optional(get, path: str) -> Any:
    try:
        return get(path)
    except OSError:
        return None


def read_console(url: str, expect_bid: Optional[str] = None,
                 get: Optional[Callable[[str], Any]] = None) -> Reading:
    """The hand connected to the console at ``url``, from its GET endpoints only, and the copy of the
    board's store the console read this session (``board.bin``). The console's view of the board is
    compared with that copy (``Reading.problems``)."""
    _valid_expect(expect_bid)
    get = get or http_get(url)
    try:
        status = get("/api/status")
    except OSError as exc:
        raise Refused(f"the console at {url} did not answer ({exc})") from exc
    if status.get("state") not in ("connected", "degraded", "maintenance"):
        raise Refused(f"no hand is connected to the console at {url} (it is {status.get('state')})")
    op = (_optional(get, "/api/operation") or {}).get("operation") or {}
    if op and op.get("state") not in ("done", "error"):
        raise Refused(f"the console is running {op.get('kind')}: run the check once it has ended")
    chain = _optional(get, "/api/visual-calibration/hand-chain") or {}
    if chain.get("state") in ("running", "stopping"):
        raise Refused("the console's measuring chain is still running: run the check after its end page")
    run = _optional(get, "/api/visual-calibration/hand-run") or {}
    if run.get("state") == "running":
        raise Refused("a hand run (a measurement or a check) is still running on the console: run the check "
                      "after it has ended")
    try:
        hand = (get("/api/hand/info") or {}).get("hand") or {}
    except OSError as exc:
        raise Refused(f"the console did not say which hand is connected ({exc})") from exc
    if not hand.get("id"):
        raise Refused("the console did not say which hand is connected")
    return read_connected(hand.get("id"), hand.get("folder"), side=status.get("board_side"),
                          hw=status.get("board_hardware_version"), units=hand.get("units") or {},
                          write_state=_optional(get, "/api/visual-calibration/board-write"),
                          expect_bid=expect_bid, where=f"the console at {url}")


def read_connected(hand_id: Optional[str], folder, side: Optional[str] = None, hw=None, firmware: Optional[int] = None,
                   units: Optional[Mapping] = None, write_state: Optional[Mapping] = None,
                   expect_bid: Optional[str] = None, where: str = "the console") -> Reading:
    """The console's connected hand as the console itself knows it, without asking it over HTTP: the
    console's end of the measuring chain calls this in its own process (read_console refuses while the
    chain runs). ``folder``: the hand's folder; ``side``, ``hw``: the board's as the console read them;
    ``firmware``: the board's firmware as the console read it (None: not known); ``units``: the hand's
    units as ``/api/hand/info`` gives them; ``write_state``: ``/api/visual-calibration/board-write``'s."""
    _valid_expect(expect_bid)
    if not hand_id:
        raise Refused("the console did not say which hand is connected")
    folder = Path(folder) if folder else None
    if folder is None or not folder.is_dir():
        raise Refused(f"the console's folder for hand {hand_id} ({folder or 'none'}) is not on this computer: run "
                      "the check on the computer the console runs on (on the Pi: ~/rig/bin/ship-check)")
    seen = _seen_boards(_yaml(folder / hand_store.HAND_FILE) or {})
    board_id = seen[0] if len(seen) == 1 else None
    if expect_bid is not None and expect_bid.upper() not in seen:
        _expect(expect_bid, board_id, f"hand {hand_id} on the console")
    if expect_bid is not None and len(seen) > 1:
        raise Refused(f"hand {hand_id} was seen with boards {', '.join(seen)}; the console does not say which "
                      "one is connected: nothing was checked")
    reading = Reading("console", f"{where} (its copy of the store, {folder / 'board.bin'})",
                      board_id=board_id, board_id_from="the hand's hand.yaml", hand_id=hand_id, hand_dir=str(folder),
                      firmware=firmware, answer={"side": side, "hw": hw})
    units = units or {}
    sources = {(u or {}).get("board_source") for u in units.values() if u} - {None}
    try:
        reading.blob = (folder / hand_store.BOARD_STORE_FILE).read_bytes()
    except OSError:
        reading.why_no_store = f"there is no copy of the board's store in {folder} (no board.bin)"
    if not sources & set(FRESH):
        reading.problems.append(
            f"the console did not read this hand's board this session (where its store is known from: "
            f"{', '.join(sorted(sources)) or 'nowhere'})")
    _compare_console(reading, units, write_state)
    return reading


def _compare_console(reading: Reading, units: Mapping, write_state: Optional[Mapping]) -> None:
    """The console's dates and summary of the board against the store copy read here."""
    try:
        store = board_store.unpack(reading.blob) if reading.blob else None
    except board_store.BoardStoreError:
        return                                   # the store check says so
    if store is None:
        return
    said = {"motor": ((units.get("motor") or {}).get("board") or {}).get("measured_at"),
            "ranges": ((units.get("ranges") or {}).get("board") or {}).get("measured_at")}
    held = {"motor": store.calibration.get("calibrated_at"), "ranges": (store.joint_ranges or {}).get("measured_at")}
    for unit, label in (("motor", "motor calibration"), ("ranges", "ranges")):
        if (units.get(unit) or {}).get("board") is not None and said[unit] != held[unit]:
            reading.problems.append(f"the console's board {label} was measured {said[unit]}, the copy's {held[unit]}")
    board = (write_state or {}).get("board") or {}
    if board.get("known"):
        roms = sorted(((store.joint_ranges or {}).get("joint_roms") or {}))
        if board.get("ranges") is not None and list(board["ranges"]) != roms:
            reading.problems.append("the console's board holds the ranges of other joints than the copy's")
        jmap = (store.joint_ranges or {}).get("joint_map") or {}
        summary = board.get("map") or {}
        if bool(summary) != bool(jmap) or (jmap and (summary.get("shape") != jmap.get("shape")
                                                     or sorted(summary.get("joints") or []) != sorted(jmap.get("knots") or {}))):
            reading.problems.append("the console's board holds another joint map than the copy's")
    side, hw = reading.answer.get("side"), reading.answer.get("hw")
    if side and store.identity.side and side != store.identity.side:
        reading.problems.append(f"the console's board is a {side} hand, the copy's a {store.identity.side} hand")
    if hw and store.identity.hw_version and normalize_hardware_version(hw) != normalize_hardware_version(store.identity.hw_version):
        reading.problems.append(f"the console's board has hardware {hw}, the copy's {store.identity.hw_version}")


# ---- the hand's records -----------------------------------------------------------------------------


def run_copies(hand_id: str, orca_home: Path, roots=()) -> tuple[dict[str, list[Path]], list[str]]:
    """Every copy of each of the hand's runs, {run name: its folders in the order looked}, and where they
    were looked for: each of ``roots`` (a rig's ``runs`` folder, or one hand's), then
    ``<orca_home>/rigs/*/runs/<hand>``."""
    places = [Path(r) for r in roots] + sorted((Path(orca_home) / "rigs").glob("*/runs"))
    copies: dict[str, list[Path]] = {}
    looked = []
    for place in places:
        folder = place / hand_id if (place / hand_id).is_dir() else place
        looked.append(str(folder))
        if not folder.is_dir():
            continue
        for run in sorted(folder.iterdir()):
            if (run / "run.yaml").is_file() and _info(run).get("hand") == hand_id and run not in copies.get(run.name, []):
                copies.setdefault(run.name, []).append(run)
    return copies, looked


def _ended(run: Path) -> bool:
    return "successful" in _info(run)


def _taken(copies: list[Path]) -> Path:
    """The copy of a run that is read: the first that has ended (its run.yaml says how), else the first. A
    copy that has not ended has no verdict, so nothing in it counts. A run can end more than once (run_hand
    --resume clears its verdict, and finish may write it twice), so an ended copy may be older than another
    copy; it still says what the console counted at that end, and ended copies that differ hold the hand
    (check_run_copies)."""
    return next((c for c in copies if _ended(c)), copies[0])


def find_runs(hand_id: str, orca_home: Path, roots=()) -> tuple[list[Path], list[str]]:
    """The hand's run folders, newest first (by name), and where they were looked for (run_copies). A run
    found more than once is taken from the first place that holds it ended, else the first (_taken);
    check_run_copies holds the hand when ended copies differ."""
    copies, looked = run_copies(hand_id, orca_home, roots)
    return [_taken(copies[k]) for k in sorted(copies, reverse=True)], looked


def _record(run: Path) -> dict[str, bytes]:
    """What the shipping check reads of a run: its run.yaml, and the .json and .yaml files of its proposed/
    and calib_*/ folders, by path in the run."""
    files = [run / "run.yaml"] + [f for d in [run / "proposed", *sorted(run.glob("calib_*"))] if d.is_dir()
                                  for f in sorted(d.rglob("*")) if f.suffix in (".json", ".yaml") and f.is_file()]
    out = {}
    for f in files:
        try:
            out[str(f.relative_to(run))] = f.read_bytes()
        except OSError:
            out[str(f.relative_to(run))] = b"(unreadable)"
    return out


def check_run_copies(copies: Mapping[str, list[Path]]) -> Optional[Item]:
    """A HOLD when a run found in several places has ended in more than one of them with records that
    differ: one copy may hold a failed check, or a verdict, the copy read does not."""
    differ = []
    for name in sorted(copies, reverse=True):
        ended = [c for c in copies[name] if _ended(c)]
        if len(ended) > 1:
            first = _record(ended[0])
            other = next((c for c in ended[1:] if _record(c) != first), None)
            if other is not None:
                differ.append(f"{name} ({ended[0].parent} and {other.parent})")
    if not differ:
        return None
    return Item(HOLD, "Run copies", f"{len(differ)} run(s) differ between the places they were found in: "
                                    f"{'; '.join(differ[:3])}{'; ...' if len(differ) > 3 else ''}",
                "Run this check where the rig's runs are (on the Pi, without --runs), or copy the runs again. If it "
                f"says the same, {TELL_DIEGO[0].lower()}{TELL_DIEGO[1:]}")


def _info(run: Path) -> dict:
    try:
        doc = read_yaml(str(run / "run.yaml"))
    except Exception:
        return {}
    return doc if isinstance(doc, dict) else {}


def _json(path: Path) -> Optional[dict]:
    doc = paths.read_json(path, missing=None)
    return doc if isinstance(doc, dict) else None


def _yaml(path: Path) -> Optional[dict]:
    """A plain read, None when the file is missing or not a mapping (hand_store.read_doc and
    calibration_store.read_document may move or rename files)."""
    if not path.is_file():
        return None
    try:
        doc = read_yaml(str(path))
    except Exception:
        return None
    return doc if isinstance(doc, dict) else None


# ---- comparing ---------------------------------------------------------------------------------------


def _number(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool)


def same(a, b, tol: float = 1e-9) -> bool:
    """Equal as data: mappings by key (as text), sequences item by item, numbers within ``tol``."""
    if isinstance(a, Mapping) and isinstance(b, Mapping):
        a, b = {str(k): v for k, v in a.items()}, {str(k): v for k, v in b.items()}
        return a.keys() == b.keys() and all(same(a[k], b[k], tol) for k in a)
    if isinstance(a, (list, tuple)) and isinstance(b, (list, tuple)):
        return len(a) == len(b) and all(same(x, y, tol) for x, y in zip(a, b))
    if _number(a) and _number(b):
        return math.isclose(float(a), float(b), rel_tol=tol, abs_tol=tol)
    return a == b


def _map_core(doc: Optional[Mapping]) -> Optional[dict]:
    """What section 18 keeps of a ``joint_map`` (empty term rows dropped, as the store drops them)."""
    if not isinstance(doc, Mapping) or not doc.get("knots"):
        return None
    terms = {part: {str(j): dict(r) for j, r in (doc.get(part) or {}).items() if r} for part in ("lin", "hinge")}
    return {"format": doc.get("format"), "kind": doc.get("kind"), "shape": doc.get("shape") or None,
            "knots": dict(doc["knots"]), "offsets": dict(doc.get("offsets") or {}), **terms}


def map_numbers(doc: Mapping) -> int:
    return (len(doc.get("knots") or {}) + len(doc.get("offsets") or {})
            + sum(len(r) for part in ("lin", "hinge") for r in (doc.get(part) or {}).values()))


def _motor_value(doc: Mapping, key: str):
    v = doc.get(key)
    if key in ("calibrated", "wrist_calibrated"):
        return bool(v)
    return None if v in (None, {}, [], "") else v


def _as_stored(doc: Mapping) -> tuple[Optional[Mapping], list[str]]:
    """The motor calibration a board write of ``doc`` leaves (board_store.pack, then unpack), and what of
    ``doc`` that write leaves out or changes; (None, why) when it cannot be written at all."""
    mine = {k: doc[k] for k in MOTOR_KEYS if k in doc}
    lost = [f"its {MOTOR_LABELS[k]} are a {type(mine[k]).__name__}, not a mapping" for k in BY_ENTRY
            if _motor_value(mine, k) is not None and not isinstance(mine[k], Mapping)]
    if lost:
        return None, lost
    try:
        stored = board_store.unpack(board_store.pack(mine, slot_bytes=1 << 20)).calibration
    except (board_store.BoardStoreError, OverflowError) as exc:
        return None, [f"a board write refuses it ({exc})"]
    for k in MOTOR_KEYS:
        theirs, kept = _motor_value(mine, k), _motor_value(stored, k)
        if same(theirs, kept):
            continue
        entries = []
        if isinstance(theirs, Mapping):
            back = {str(e): v for e, v in kept.items()} if isinstance(kept, Mapping) else {}
            of = "motor " if k == "motor_limits" else ""
            entries = [f"{MOTOR_LABELS[k]} of {of}{e} ({_shown(v)})" for e, v in theirs.items()
                       if str(e) not in back or not same(v, back[str(e)])]
        lost += entries or [f"{MOTOR_LABELS[k]} ({_shown(theirs)})"]
    return stored, lost


def _shown(value) -> str:
    return json.dumps(value, default=str)


def _joints(names) -> str:
    names = list(names)
    return ", ".join(names) if len(names) <= 4 else f"{len(names)} joints"


def _hw_text(hw) -> str:
    v = normalize_hardware_version(hw)
    return f"{v // 100}.{v // 10 % 10}.{v % 10}" if v is not None else "?"


# ---- the checks ----------------------------------------------------------------------------------------


def check_store(reading: Reading) -> tuple[Item, Optional[board_store.BoardStore]]:
    title = "Store"
    if reading.blob is None:
        return Item(FAIL, title, reading.why_no_store or "the board holds no calibration store",
                    "Run Write to board in the console (the chain's third step). If it is refused or this "
                    "stays, tell Diego."), None
    try:
        store = board_store.unpack(reading.blob)
    except board_store.BoardStoreError as exc:
        return Item(FAIL, title, f"the store does not read ({exc})",
                    "Run Write to board in the console again. If this stays, tell Diego."), None
    crc = int.from_bytes(reading.blob[14:16], "little")
    says = (f"{len(reading.blob)} bytes, sequence {store.sequence}, CRC 0x{crc:04X} valid, calibrated flag "
            f"{'set' if store.calibration.get('calibrated') else 'NOT set'}")
    if reading.problems:
        return Item(FAIL, title, f"{says}; but {'; '.join(reading.problems)}",
                    "Press Reconnect in the console's header (the console reads the board at connect), then "
                    "run this check again. If it says the same, tell Diego."), store
    if not store.calibration.get("calibrated"):
        return Item(FAIL, title, says, "Run the whole chain again (Start measuring): it calibrates the motors "
                                       "and writes the board."), store
    return Item(OK, title, says), store


def check_identity(reading: Reading, store) -> tuple[Item, Optional[str]]:
    """Serial, side, hardware and firmware: the board's own answer (port) and its store's section 1,
    which must agree."""
    title = "Identity"
    ident = store.identity if store is not None else board_store.BoardIdentity()
    said = reading.answer
    serial = said.get("serial") or ident.serial
    side = said.get("side") or ident.side
    hw = said.get("hw") or ident.hw_version
    hand_id = hand_store.resolve_hand_id(serial, reading.board_id) or reading.hand_id
    problems = []
    if store is not None and reading.source == "port":
        for key, mine in (("serial", ident.serial), ("side", ident.side)):
            if said.get(key) and mine and said[key] != mine:
                problems.append(f"the board says {key} {said[key]}, its store {mine}")
        if said.get("hw") and ident.hw_version and \
                normalize_hardware_version(said["hw"]) != normalize_hardware_version(ident.hw_version):
            problems.append(f"the board says hardware {_hw_text(said['hw'])}, its store {_hw_text(ident.hw_version)}")
    if reading.hand_id and serial and reading.hand_id != serial:
        who = "the console's hand" if reading.source == "console" else "the hand folder's hand"
        problems.append(f"{who} is {reading.hand_id}, the store's serial {serial}")
    if reading.firmware is not None:
        fw = f"firmware {reading.firmware}"
        if reading.firmware < FIRST_STORE_FIRMWARE:
            problems.append(f"firmware {reading.firmware} keeps no calibration (needs {FIRST_STORE_FIRMWARE} or later)")
    elif reading.source == "port":
        fw = "firmware not reported"
        problems.append("the board did not report its firmware version")
    elif store is not None:
        fw = (f"firmware {FIRST_STORE_FIRMWARE} or later (not reported {'in a dump' if reading.source == 'dump' else 'by the console'};"
              " only that firmware keeps a store)")
    else:
        fw = "firmware not known"
    if not serial:
        problems.append("the board has no serial (ser-xxxx)")
    if not side:
        problems.append("the board does not say which side it is")
    if not hw:
        problems.append("the board does not say its hardware version")
    config = said.get("config") or ident.config
    says = (f"serial {serial or '-'}, {side or '?'} hand, hardware {_hw_text(hw) if hw else '?'}, {fw}"
            + (f", sensing config {config}" if config else ""))
    if problems:
        firmware_old = reading.firmware is not None and reading.firmware < FIRST_STORE_FIRMWARE
        todo = ("Diego flashes firmware 4; don't flash it yourself. " if firmware_old else "") + \
            f"{TELL_DIEGO} The board's identity is set when it is provisioned."
        return Item(FAIL, title, f"{says}; {'; '.join(problems)}", todo), hand_id
    return Item(OK, title, says), hand_id


def check_motor(store, hand_dir: Optional[Path]) -> Item:
    title = "Motor calibration"
    if store is None:
        return Item(FAIL, title, "not checked: no store was read", "See Store.")
    cal = store.calibration
    missing = [label for key, label in REQUIRED_MOTOR.items() if _motor_value(cal, key) is None]
    if missing:
        return Item(FAIL, title, f"the board lacks: {', '.join(missing)}",
                    "Run the whole chain again (Start measuring): it calibrates the motors and writes the board.")
    path = hand_dir / hand_store.CALIBRATION_FILE if hand_dir else None
    if path is None or not path.is_file():
        return Item(FAIL, title, f"the hand's calibration.yaml is not on this computer (looked in {hand_dir or '-'})",
                    "Run this check where the hand's files are (on the Pi: --console), or pass --hand-dir.")
    doc = _yaml(path) or {}
    if doc.get(IN_PROGRESS):                       # a calibration run that stopped before it finished
        return Item(FAIL, title, f"the hand's calibration.yaml holds calibration {doc.get('sequence')} of "
                                 f"{doc.get('calibrated_at')}, which stopped before it finished",
                    "Run the whole chain again (Start measuring): it calibrates the motors and writes the board. "
                    f"If the calibration stops again, {TELL_DIEGO[0].lower()}{TELL_DIEGO[1:]}")
    stored, lost = _as_stored(doc)
    if lost:
        what = f"a board write leaves out or changes {'; '.join(lost)}" if stored is not None else "; ".join(lost)
        return Item(FAIL, title, f"the board cannot hold all of the hand's calibration.yaml: {what}",
                    f"{TELL_DIEGO} Write to board cannot fix this: the board has no place for it as it is.")
    differ = [k for k in MOTOR_KEYS if not same(_motor_value(stored, k), _motor_value(cal, k))]
    stamp = f"calibration {cal.get('sequence')} of {cal.get('calibrated_at')}"
    if differ:
        theirs = f"calibration {doc.get('sequence')} of {doc.get('calibrated_at')}"
        return Item(FAIL, title, f"the board holds {stamp}, the hand's calibration.yaml {theirs}; they differ in "
                                 f"{', '.join(MOTOR_LABELS[k] for k in differ)}",
                    "Run Write to board in the console. If the board then still differs, or the calibration was "
                    "redone after the measurement, tell Diego.")
    prints = len(cal.get("fingerprint") or {})
    return Item(OK, title, f"{stamp}, {len(cal.get('motor_limits') or {})} motors, {prints} joint fingerprints: "
                           "the same as the hand's calibration.yaml")


def _board_run(store) -> tuple[Optional[str], Optional[str]]:
    m = run_hand.SOURCE.match(str((store.joint_ranges or {}).get("source") or ""))
    return (m["run"], m["rig"]) if m else (None, None)


def check_ranges_map(store, runs: list[Path]) -> Item:
    """Sections 16 and 18, and that both are what one rig run staged (the map measured with those ranges)."""
    title = "Ranges and map"
    if store is None:
        return Item(FAIL, title, "not checked: no store was read", "See Store.")
    ranges = store.joint_ranges or {}
    roms = ranges.get("joint_roms") or {}
    jmap = ranges.get("joint_map")
    redo = "Run the whole chain again (Start measuring): it measures and writes the board."
    if not roms:
        return Item(FAIL, title, "the board holds no measured joint ranges (section 16)", redo)
    if not _map_core(jmap):
        return Item(FAIL, title, f"the board holds ranges of {len(roms)} joints but no joint map (section 18)", redo)
    run_name, rig = _board_run(store)
    if run_name is None:
        return Item(FAIL, title, f"the board's ranges were not measured by a run on the camera rig "
                                 f"(source: {ranges.get('source') or 'none'})", f"{redo} {TELL_DIEGO}")
    run = next((r for r in runs if r.name == run_name), None)
    if run is None:
        return Item(FAIL, title, f"the board's ranges come from run {run_name}, which is not on this computer",
                    "Run this check where the rig's runs are (on the Pi), or pass --runs.")
    staged = _yaml(run / "proposed" / hand_store.JOINT_RANGES_FILE)
    if staged is None:
        return Item(FAIL, title, f"run {run_name} holds no staged joint_ranges.yaml to compare the board with",
                    TELL_DIEGO)
    if not same(roms, staged.get("joint_roms") or {}):
        return Item(FAIL, title, f"the board's ranges are not the ones run {run_name} staged",
                    "Run Write to board in the console. If this stays, tell Diego.")
    if not same(_map_core(jmap), _map_core(staged.get("joint_map"))):
        return Item(FAIL, title, f"the board's joint map is not the one run {run_name} measured with these ranges",
                    "Run Write to board in the console. If this stays, tell Diego.")
    return Item(OK, title, f"ranges of {len(roms)} joints and a {jmap.get('kind')} map ({map_numbers(jmap)} numbers, "
                           f"shape {jmap.get('shape') or '-'}), both staged by run {run_name}")


def _checks_of(measured: Path, runs: list[Path]) -> list[Path]:
    out = []
    for run in runs:
        if not run_hand.is_check(run):
            continue
        of = _info(run).get("check_of") or (_json(run / "proposed" / "check.json") or {}).get("of")
        if of and Path(str(of)).name == measured.name:
            out.append(run)
    return out


def check_measurement(store, runs: list[Path], looked: list[str], accept_warning: bool) -> tuple[list[Item], Optional[Path]]:
    """The newest successful measurement: the board's, with no joint left unmeasured, accepted
    without a warning, measured with the board's motor calibration."""
    title = "Measurement"
    measurements = [r for r in runs if not run_hand.is_check(r)]
    newest = next((r for r in measurements if run_hand.outcome(r)["successful"]), None)
    items = []
    if newest is None:
        return [Item(FAIL, title, f"no successful measurement of this hand in the records (looked in "
                                  f"{', '.join(looked) or '-'})",
                     "Run the whole chain (Start measuring), or run this check where the rig's runs are.")], None
    later = measurements[:measurements.index(newest)]
    running = [r for r in later if "successful" not in _info(r) and "still running" in str(run_hand._ended(r))]
    if running:
        items.append(Item(HOLD, "Later measurement", f"{running[0].name} is still running",
                          "Wait for its end page, then run this check again."))
    if later:
        info = _info(later[0])
        why = info.get("why") if "successful" in info else "it has no verdict (stopped before one, or still running)"
        items.append(Item(INFO, "Later measurements", f"{len(later)} after {newest.name} did not succeed; the newest, "
                                                      f"{later[0].name}: {why}"))
    board_run = _board_run(store)[0] if store is not None else None
    o = run_hand.outcome(newest)
    acc = _json(newest / "proposed" / "accuracy.json") or {}
    problems, held = [], []
    todo = ""
    if board_run and board_run != newest.name:
        theirs = next((r for r in measurements if r.name == board_run), None)
        state = check_camera_check(theirs, runs, accept_warning).says if theirs is not None else "not on this computer"
        problems.append(f"the board holds the ranges of run {board_run} ({state}), but the newest successful "
                        f"measurement is {newest.name}")
        todo = ("Run Write to board in the console, then the check with the cameras, then this check again. "
                "If it says the same, tell Diego.")
    if o.get("missing"):
        problems.append(f"{len(o['missing'])} joint(s) were not measured ({', '.join(o['missing'])})")
        todo = f"Set this hand aside. {TELL_DIEGO}"
    calib = _yaml(newest / f"calib_q{newest.name}" / hand_store.CALIBRATION_FILE)
    if calib is None:
        problems.append(f"its calibration archive (calib_q{newest.name}/calibration.yaml) is missing, so the motor "
                        "calibration its map was measured with cannot be checked")
        todo = todo or TELL_DIEGO
    elif store is not None:
        mine = (store.calibration.get("sequence"), store.calibration.get("calibrated_at"))
        then = (calib.get("sequence"), calib.get("calibrated_at"))
        if mine != then:
            problems.append(f"it was measured with calibration {then[0]} of {then[1]}, the board holds "
                            f"{mine[0]} of {mine[1]}: the map is off after a recalibration")
            todo = todo or "Measure the hand again (Start measuring): the map only fits the calibration it was measured with."
    if acc.get("verdict") == "warn":
        held.append(f"it was accepted with a warning: {acc.get('why') or 'see its end page'}")
    says = f"{newest.name}, held-out accuracy {acc.get('verdict') or '?'}"
    claims = (["it is the board's"] if board_run == newest.name else []) + \
        (["measured with the board's motor calibration"] if store is not None and calib is not None else [])
    if problems:
        items.insert(0, Item(FAIL, title, f"{says}; {'; '.join(problems)}", todo))
    elif held and not accept_warning:
        items.insert(0, Item(HOLD, title, f"{says}; {'; '.join(held)}", f"{TELL_DIEGO} He decides before the hand ships."))
    else:
        items.insert(0, Item(OK, title, f"{says}{'; ' + '; '.join(held) + ' (accepted)' if held else ''}"
                                         + (f"; {', '.join(claims)}" if claims else "")))
    return items, newest


def _aside_why(verdict: Mapping) -> str:
    """Why a check set the hand aside (scoring.check_verdict: the commanded error, the motor error, or both)."""
    why = (["the commanded error is over its limit"] if verdict.get("steer_high") else []) + \
        (["the motor error is high"] if verdict.get("motor_high") else [])
    return " and ".join(why) or "its errors are too high"


LIFT = "Diego decides before the hand ships; once he has, he runs this check with --accept-set-aside {run}."


def check_camera_check(measured: Optional[Path], runs: list[Path], accept_warning: bool,
                       lifted: frozenset = frozenset()) -> Item:
    """The newest check of the measurement, judged by today's rules; held when any check of the hand set
    it aside, unless Diego lifted that check (``lifted``: run names)."""
    title = "Check"
    if measured is None:
        return Item(FAIL, title, "not checked: no successful measurement", "See Measurement.")
    checks = _checks_of(measured, runs)
    again = "Run Check with the cameras on its own in the console, then this check again."
    if not checks:
        return Item(FAIL, title, f"measurement {measured.name} has no camera check", again)
    run = checks[0]
    info = _info(run)
    if "successful" not in info:
        return Item(FAIL, title, f"its newest check {run.name} has no verdict (still running, or stopped before one)",
                    "Wait for it to end. Else " + again[0].lower() + again[1:])
    res = _json(run / "proposed" / "check.json")
    if not res:
        return Item(FAIL, title, f"its newest check {run.name} ended without its numbers: {info.get('why') or '?'}", again)
    if res.get("differs"):
        return Item(FAIL, title, f"its newest check {run.name} ran with other ranges in force than the measurement's "
                                 f"({_joints(res['differs'])}): it says nothing about the map",
                    "Press Reconnect in the console's header (the ranges take effect at connect), then run Check with "
                    "the cameras on its own, then this check again.")
    in_force = _yaml(run / f"calib_c{run.name}" / hand_store.JOINT_RANGES_FILE)
    staged = _yaml(measured / "proposed" / hand_store.JOINT_RANGES_FILE)
    if in_force is None or staged is None:
        return Item(FAIL, title, f"its newest check {run.name} has no record of the ranges and map it ran with, or "
                                 f"{measured.name} staged none", TELL_DIEGO)
    if not same(_map_core(in_force.get("joint_map")), _map_core(staged.get("joint_map"))):
        return Item(FAIL, title, f"its newest check {run.name} ran with another joint map in force than the "
                                 "measurement's: it says nothing about the map",
                    "Press Reconnect in the console's header (the map takes effect at connect), then run Check with "
                    "the cameras on its own, then this check again.")
    if info.get("successful") is False and res.get("ok") is not False:
        return Item(FAIL, title, f"its newest check {run.name} failed: {info.get('why') or '?'}", again)
    judged = scoring.rejudge(res)
    v = judged["verdict"]
    steer = f"commanded error {v['steer']:.2f}°" if v.get("steer") is not None else "commanded error not scored"
    if v["state"] == "fail":
        todo = {scoring.SET_ASIDE: f"Set this hand aside and tell Diego: {_aside_why(v)}, and measuring again "
                                   "does not fix it.",
                scoring.REMEASURE: "Re-measure the hand from the console's end page (it says what it starts from). "
                                   f"If it failed before, set it aside. {TELL_DIEGO}",
                scoring.CHECK_AGAIN: "Check that the hand sits firmly on the rods and no cable pulls. " + again,
                }.get(v.get("action"), TELL_DIEGO)
        return Item(FAIL, title, f"its newest check {run.name} fails today's rules: {'; '.join(v.get('fail') or [])}", todo)
    if v["state"] == "warn" and not accept_warning:
        return Item(HOLD, title, f"its newest check {run.name} passed with a warning: {'; '.join(v.get('look_at') or [])}",
                    f"{TELL_DIEGO} He decides before the hand ships.")
    aside = next(((c, why) for c in checks[1:] if c.name not in lifted and (why := _set_aside(c))), None)
    if aside is not None:
        return Item(HOLD, title, f"its newest check {run.name} passes, but an earlier check of it, {aside[0].name}, set the "
                                 f"hand aside ({aside[1]})", f"{TELL_DIEGO} {LIFT.format(run=aside[0].name)}")
    other = next(((c, why) for c in runs if run_hand.is_check(c) and c not in checks and c.name not in lifted
                  and (why := _set_aside(c))), None)
    if other is not None:
        of = Path(str(_info(other[0]).get("check_of") or "?")).name
        return Item(HOLD, title, f"its newest check {run.name} passes, but check {other[0].name} (of {of}) set the hand "
                                 f"aside ({other[1]}): a re-measure does not lift that",
                    f"{TELL_DIEGO} {LIFT.format(run=other[0].name)}")
    note = f" (warning accepted: {'; '.join(v.get('look_at') or [])})" if v["state"] == "warn" else ""
    return Item(OK, title, f"its newest check {run.name} passes today's rules ({steer}, {judged.get('n')} of "
                           f"{judged.get('poses')} poses){note}")


def _set_aside(check_run: Path) -> Optional[str]:
    """Why a check that ended, with the measurement's ranges in force, set the hand aside by today's rules
    (the commanded or the motor error too high); None when it did not."""
    res = _json(check_run / "proposed" / "check.json")
    if "successful" not in _info(check_run) or not res or res.get("differs"):
        return None
    v = scoring.rejudge(res)["verdict"]
    return _aside_why(v) if v.get("action") == scoring.SET_ASIDE else None


def check_failed_in_a_row(runs: list[Path], maps: Mapping, lifted: frozenset = frozenset(),
                          judge: Optional[Callable[[Path], Optional[dict]]] = None,
                          orca_home: Optional[Path] = None) -> Optional[Item]:
    """A HOLD when maps of the hand failed their checks for the map one after another through re-measures,
    FAILED_IN_A_ROW_SET_ASIDE of them: the console then sets the hand aside. Such runs of failures are
    read three ways, and any one of them holds the hand:
    - start_from.failed_row from each failed map back over ``maps``, the hand's maps as they are now;
    - the same walk, where a re-measure's record names no failed map, stepping to the measurement checked
      before it by name;
    - the console's own count when each check that failed for its map ended (start_from.failed_row over
      the checks up to that one of the console's rig, _console_rigs): a later check of an older map
      changes the order of the maps, but not what the console said then.
    Diego lifts a run of failures by naming its newest map, which lifts every map in it; a run with a
    map outside every lifted run still holds. When too many runs name no rig to try every console they
    may have belonged to, and enough maps failed for a set-aside, the hand is held too."""
    judge = functools.cache(judge or _judged)
    rigs_home = Path(orca_home) / "rigs" if orca_home is not None else None
    rows = _failed_rows(runs, maps, judge, rigs_home)
    covered = {name for (top, row) in rows if top in lifted for name in row}
    for (top, row), check in rows.items():
        if len(row) >= start_from.FAILED_IN_A_ROW_SET_ASIDE and not set(row) <= covered:
            when = f" when check {check} ended" if check else ""
            return Item(HOLD, "Set aside", f"maps {', '.join(reversed(row))} failed their checks for the map one after "
                                           f"another through re-measures: the hand was set aside{when}",
                        f"{TELL_DIEGO} {LIFT.format(run=top)}")
    unsure = _console_rigs(runs, rigs_home)[1]
    failed = sorted({of.name for _, of, res in start_from.checks_in(runs, judge=judge) if start_from.map_failed(res)},
                    reverse=True)
    if unsure and len(failed) >= start_from.FAILED_IN_A_ROW_SET_ASIDE and failed[0] not in lifted:
        shown = ", ".join(unsure[:4]) + (", ..." if len(unsure) > 4 else "")
        return Item(HOLD, "Set aside", f"{len(failed)} maps failed their checks for the map, and {len(unsure)} runs "
                                       f"({shown}) name no rig and are not in a rig's folder: which console counted "
                                       "them cannot be told, so a set-aside cannot be ruled out",
                    "Run this check where the rig's runs are (on the Pi, without --runs). If it says the same, "
                    f"{TELL_DIEGO[0].lower()}{TELL_DIEGO[1:]} {LIFT.format(run=failed[0])}")
    return None


def _failed_rows(runs: list[Path], maps: Mapping, judge,
                 rigs_home: Optional[Path] = None) -> dict[tuple[str, tuple], Optional[str]]:
    """Every run of failed maps check_failed_in_a_row reads, {(newest map, row newest first): the check whose
    end the console counted it at, None when the maps as they are now say so}, newest map first."""
    by_name = {r.name: r for r in runs}
    starts: dict[str, Any] = {}

    def start_of(name: str):
        if name not in starts:
            starts[name] = _info(by_name[name]).get("start_from") if name in by_name else None
        return starts[name]

    def start_in(group: frozenset):                # as the console reads it: its own rig's runs only
        return lambda name: start_of(name) if name in group else None

    measured = {r.name for r in runs if not run_hand.is_check(r)}
    failed = _failed_maps(runs, maps)
    checked_of = set()
    for run in runs:
        res = judge(run) if run.name not in measured else None
        of = (_info(run).get("check_of") or res.get("of")) if res is not None else None
        if of:
            checked_of.add(Path(str(of)).name)
    checked = [r.name for r in runs if r.name in measured and r.name in checked_of]
    found: dict[tuple[str, tuple], Optional[str]] = {}
    for top in failed:
        for row in (start_from.failed_row(maps, start_of, top), _row_by_name(top, set(failed), checked, start_of)):
            found[(top, tuple(row))] = None
    checks = start_from.checks_in(runs, judge=judge)
    groups = _console_rigs(runs, rigs_home)[0]
    for check, of, res in checks:
        if not start_from.map_failed(res):
            continue
        for group in groups:
            if check.name in group:
                then = start_from.maps_in(c for c in checks if c[0].name in group and c[0].name <= check.name)
                row = start_from.failed_row(then, start_in(group), of.name)
                found.setdefault((of.name, tuple(row)), check.name)
    return dict(sorted(found.items(), key=lambda kv: (kv[0][0], len(kv[0][1]), kv[1] is None), reverse=True))


MAX_UNKNOWN_RIG_UNITS = 6     # runs without a rig, by measurement, tried in every combination up to this many


def _resolved(path: Path) -> Path:
    try:
        return path.resolve()
    except OSError:
        return path.absolute()


def _rigs_of(run: Path, rigs_home: Optional[Path] = None) -> frozenset:
    """The rigs whose console counted ``run``: the one its run.yaml names (where it was taken), and the rig
    whose folder it is in when that is a real rig folder, ``<rigs_home>/<rig>/runs/<hand>/<run>``
    (``rigs_home``: ``<orca_home>/rigs``; that rig's console counts its folder). A --runs copy's path tells
    nothing, whatever it looks like. None when neither tells (an old run.yaml in a --runs copy)."""
    rigs = set()
    named = _info(run).get("rig")
    if named not in (None, ""):
        rigs.add(str(named))
    if rigs_home is not None and run.parent.parent.name == "runs" and \
            _resolved(run.parent.parent.parent.parent) == _resolved(Path(rigs_home)):
        rigs.add(run.parent.parent.parent.name)
    return frozenset(rigs)


def _console_rigs(runs: list[Path], rigs_home: Optional[Path] = None) -> tuple[list[frozenset], list[str]]:
    """The groups of run names one console may have counted together, its rig's runs, and the runs
    without a rig that could not all be tried (``[]`` when they could).

    A run's rigs are _rigs_of's, not the folder it was found in: find_runs takes one rig's runs from
    several folders when a --runs copy holds some of them. A run with no rig could be any rig's, and
    start_from.failed_row is not monotone in the runs it sees (a passing map between two failures ends
    the row), so no one group is the stricter reading. The runs without a rig are taken by measurement
    (a measurement with its checks), and each rig's runs are tried with every combination of them, up to
    MAX_UNKNOWN_RIG_UNITS of them; the runs without a rig alone the same way, and each folder's runs. A
    check is replayed in every group it is in, and the hold of any one counts. With more of them, each
    rig alone, with all of them, and the folders are tried, and the runs are returned as not tried."""
    rigs = {r.name: _rigs_of(r, rigs_home) for r in runs}
    unknown = [r for r in runs if not rigs[r.name]]
    units: dict[str, set] = {}
    measured = {r.name for r in unknown if not run_hand.is_check(r)}
    for r in unknown:
        of = None if r.name in measured else Path(str(_info(r).get("check_of") or "")).name
        units.setdefault(of if of in measured else r.name, set()).add(r.name)
    parts = list(units.values())
    if len(parts) <= MAX_UNKNOWN_RIG_UNITS:
        extras = [frozenset().union(*(p for i, p in enumerate(parts) if mask >> i & 1)) for mask in range(1 << len(parts))]
        unsure: list[str] = []
    else:
        extras = [frozenset(), frozenset(r.name for r in unknown)]
        unsure = sorted(r.name for r in unknown)
    named = {rig for rs in rigs.values() for rig in rs}
    bases = [frozenset(n for n, rs in rigs.items() if rig in rs) for rig in named] + [frozenset()]
    groups = {base | extra for base in bases for extra in extras} - {frozenset()}
    groups |= {frozenset(r.name for r in runs if r.parent == folder) for folder in {r.parent for r in runs}}
    return sorted(groups, key=sorted), unsure


def _row_by_name(top: str, failed: set, checked: list[str], start_of) -> list[str]:
    """start_from.failed_row's walk from ``top``, stepping where a re-measure names no failed map to the
    measurement checked before it by name (``checked``: measurement names, newest first)."""
    row, name = [], top
    while name in failed and name not in row:
        row.append(name)
        start = start_of(name)
        if not isinstance(start, Mapping):
            break                                  # not a re-measure: the failures before it are another story
        if start.get("failed"):
            name = Path(str(start["failed"])).name
        else:
            later = checked[checked.index(name) + 1:] if name in checked else []
            name = later[0] if later else None
    return row


# ---- lineage: hand_study.start_from's rule over every run find_runs found (every rig's, and --runs) ---------
# On the Pi (one rig) that is start_from's own; elsewhere a parent or failed map may come from another rig.


def _judged(check_run: Path) -> Optional[dict]:
    try:
        return start_from.judged(check_run)
    except Exception:                                  # a run.yaml that does not read: tells nothing
        return None


def _maps(runs: list[Path], judge=_judged) -> dict[str, tuple[Path, dict]]:
    """start_from.maps_of over ``runs``: each checked measurement's newest check that ended with numbers and its
    ranges in force, judged by today's rules, the map of the newest check first."""
    return start_from.maps_in(start_from.checks_in(runs, judge=judge))


def _failed_maps(runs: list[Path], maps: Mapping) -> list[str]:
    """The measurements in ``runs`` whose newest check (``maps``) failed for its map by today's rules
    (start_from.map_failed), newest first."""
    measured = {r.name for r in runs if not run_hand.is_check(r)}
    return sorted((name for name, (_, res) in maps.items() if name in measured and start_from.map_failed(res)),
                  reverse=True)


def _traced(name: str, runs: list[Path]) -> list[tuple[str, Optional[str]]]:
    """start_from.traced over ``runs``: the parents (start_from.parent_info) nearest first; where a parent
    cannot be told, the newest successful measurement before that run stands in for it (its name second)."""
    by_name = {r.name: r for r in runs}
    out: list[tuple[str, Optional[str]]] = []
    cur, seen = name, {name}
    while True:
        lost, step_seen = None, {cur}
        while cur in by_name:
            try:
                parent, how = start_from.parent_info(by_name[cur])
            except Exception:
                parent, how = None, start_from.UNKNOWN
            if how == start_from.UNKNOWN:
                lost = cur
                break
            if parent is None or parent in step_seen:
                break
            if parent in seen:
                return out
            step_seen.add(parent)
            seen.add(parent)
            out.append((parent, None))
            cur = parent
        if lost is None:
            return out
        guess = next((r.name for r in runs if r.name < lost and not run_hand.is_check(r)
                      and run_hand.outcome(r)["successful"]), None)
        if not guess or guess in seen:
            return out
        seen.add(guess)
        out.append((guess, lost))
        cur = guess


def check_lineage(measured: Optional[Path], runs: list[Path], maps: Mapping) -> Optional[Item]:
    """A HOLD when ``measured`` was measured from a map whose check failed for its map, directly or through
    others, or is in the lineage of one: start_from never starts a re-measure from such a map (Diego,
    4 Dec: it inherited the failed map's knots, or passed on its faults). None when it is neither."""
    if measured is None:
        return None
    failed = [f for f in _failed_maps(runs, maps) if f != measured.name]      # its own check: see Check
    if not failed:
        return None
    todo = f"{TELL_DIEGO} He decides before the hand ships (a re-measure would start from a map outside these lineages)."
    line = _traced(measured.name, runs)
    hit = next((i for i, (anc, _) in enumerate(line) if anc in failed), None)
    if hit is not None:
        how = "directly" if hit == 0 else f"{hit + 1} maps down"
        stand_in = next((for_ for _, for_ in line[:hit + 1] if for_), None)
        says = (f"{measured.name} was measured from {line[hit][0]} ({how}), whose check failed for its map: "
                "it inherited its knots")
        if stand_in:
            says += f" (taken so: the parent of {stand_in} cannot be told, the newest successful measurement before it stands in)"
        return Item(HOLD, "Lineage", says, todo)
    for f in failed:
        if measured.name in (anc for anc, _ in _traced(f, runs)):
            return Item(HOLD, "Lineage", f"{measured.name} is in the lineage of {f}, whose check failed for its map: "
                                         "it may have passed on its faults", todo)
    return None


def check_board_known(item: Item, reading: Reading, hand_dir: Optional[Path]) -> Item:
    """The board id must be one the hand's folder has seen this hand with."""
    seen = _seen_boards(_yaml(hand_dir / hand_store.HAND_FILE) or {}) if hand_dir else []
    if not reading.board_id or not seen or reading.board_id in seen:
        return item
    return Item(FAIL, item.title, f"{item.says}; board {reading.board_id} is not one the hand's hand.yaml has seen "
                                  f"it with ({', '.join(seen)})",
                f"{TELL_DIEGO} The board may have been replaced, or this is another hand's board.")


def info_items(store, hand_dir: Optional[Path]) -> list[Item]:
    """What never decides: sections this version does not know, the dates, the touch zero."""
    if store is None:
        return []
    unknown = store.unknown_sections
    items = [Item(INFO, "Unknown sections",
                  ", ".join(f"section {s.type_code} ({len(s.body)} bytes, {s.count} records)" for s in unknown)
                  + " on the board: a newer writer's, kept as they are" if unknown else "none")]
    units = store.units or {}
    items.append(Item(INFO, "Unit dates (section 17)", "; ".join(
        f"{u}: measured {d.get('measured_at')}, chosen {d.get('chosen_at')} ({d.get('source')})"
        for u, d in sorted(units.items())) or "none"))
    touch = any(store.calibration.get(k) for k in ("sensor_offsets", "resultant_offsets", "taxel_noise_gates"))
    if touch:
        items.append(Item(INFO, "Touch zero", "on the board (sections 10-13); not checked here"))
    if hand_dir is not None:
        mine = _yaml(hand_dir / hand_store.JOINT_RANGES_FILE)
        roms = (store.joint_ranges or {}).get("joint_roms") or {}
        if mine and roms and not (same(mine.get("joint_roms") or {}, roms)
                                  and same(_map_core(mine.get("joint_map")), _map_core((store.joint_ranges or {}).get("joint_map")))):
            items.append(Item(INFO, "Hand's joint_ranges.yaml", "this computer's file holds other ranges or another "
                                                                 "map than the board (the board is what ships)"))
    return items


def evaluate(reading: Reading, orca_home: Optional[Path] = None, hand_dir: Optional[str] = None, runs=(),
             accept_warning: bool = False, accept_set_aside=()) -> Report:
    orca_home = Path(orca_home) if orca_home else hand_store.orca_home()
    store_item, store = check_store(reading)
    identity_item, hand_id = check_identity(reading, store)
    folder = Path(hand_dir) if hand_dir else Path(reading.hand_dir) if reading.hand_dir else \
        (orca_home / hand_store.HANDS_DIR / hand_id if hand_id else None)
    identity_item = check_board_known(identity_item, reading, folder)
    copies, looked = run_copies(hand_id, orca_home, runs) if hand_id else ({}, [])
    found = [_taken(copies[k]) for k in sorted(copies, reverse=True)]
    items = [identity_item, store_item, check_motor(store, folder), check_ranges_map(store, found)]
    measured_items, measured = check_measurement(store, found, looked, accept_warning)
    lifted = frozenset(Path(str(r)).name for r in accept_set_aside or ())
    judge = functools.cache(_judged)
    maps = _maps(found, judge)
    extra = [i for i in (check_lineage(measured, found, maps),
                         check_failed_in_a_row(found, maps, lifted, judge, orca_home),
                         check_run_copies(copies)) if i is not None]
    items += measured_items[:1] + [check_camera_check(measured, found, accept_warning, lifted)] + extra + \
        measured_items[1:]
    items += info_items(store, folder)
    return Report(reading, hand_id, items)


def parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="python -m hand_study.ship_check", allow_abbrev=False,   # pi/ship-check matches whole options
                                description="Is this hand ready to ship? Reads its board and its records; "
                                            "never writes a board.")
    src = p.add_mutually_exclusive_group(required=True)
    src.add_argument("--dump", metavar="FILE", help="a board store dump (<BID>.bin)")
    src.add_argument("--port", metavar="PORT", help="the hand board's serial port, read-only (never scanned)")
    src.add_argument("--console", nargs="?", const=DEFAULT_CONSOLE, metavar="URL",
                     help=f"the running rig console (default {DEFAULT_CONSOLE}), GET endpoints only")
    p.add_argument("--expect-bid", metavar="BID", help="refuse any other board id")
    p.add_argument("--hand-dir", metavar="DIR", help="the hand's folder (default <orca home>/hands/<hand>)")
    p.add_argument("--orca-home", metavar="DIR", help="where hands/ and rigs/ are (default $ORCA_HOME, else ~/.orca)")
    p.add_argument("--runs", metavar="DIR", action="append", default=[],
                   help="more run folders: a rig's runs/ or one hand's (looked in first)")
    p.add_argument("--accept-warning", action="store_true",
                   help="a measurement or check that passed with a warning counts as passed (Diego only)")
    p.add_argument("--accept-set-aside", metavar="RUN", action="append", default=[],
                   help="a check (or the newest failed map of a run of failures) that set the hand aside, lifted "
                        "(Diego only; repeat for each)")
    p.add_argument("--json", action="store_true", help="print the result as JSON")
    return p


def main(argv=None) -> int:
    args = parser().parse_args(argv)
    orca_home = Path(args.orca_home).expanduser() if args.orca_home else hand_store.orca_home()
    hand_dir, runs = args.hand_dir and str(Path(args.hand_dir).expanduser()), [Path(r).expanduser() for r in args.runs]
    try:
        if args.dump:
            reading = read_dump(str(Path(args.dump).expanduser()), args.expect_bid)
        elif args.port:
            reading = read_port(args.port, args.expect_bid)
        else:
            reading = read_console(args.console, args.expect_bid)
    except Refused as exc:
        print(json.dumps({"ready": False, "refused": str(exc)}) if args.json else f"REFUSED: {exc}")
        return 2
    report = evaluate(reading, orca_home, hand_dir, runs, args.accept_warning, args.accept_set_aside)
    print(json.dumps(report.as_dict(), indent=1) if args.json else report.text())
    return 0 if report.ready else 1


if __name__ == "__main__":
    sys.exit(main())
