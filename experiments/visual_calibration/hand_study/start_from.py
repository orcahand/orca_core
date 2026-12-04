"""What a re-measure of a hand starts from, put in force before it measures (Diego, 4 Dec).

The coupled map's fit places its knots at the rest share of the ranges in force (joint_map_fit.fit), so a
measurement inherits the map in force when it was measured, its parent (night 3-4 Dec, hand-D: P7 was
fitted on P6's ranges and inherited P6's bad thumb_dip stop; P8 was fitted on P7's). Knots from a recent good
map of the same hand beat the measurement's own stops by 0.015-0.03 deg of commanded error and refit the
three bad measurements 0.07 deg better than they came out (fixedknots, knotsval); the model's ranges as knots
cost about 0.10 deg on every map. So a re-measure after a check that failed for its map (a joint over its
limit, scoring.check_verdict's map_fail) starts from (Diego, 4 Dec):

- the newest good map of the hand on this rig (`choose`): a successful measurement whose newest check with
  its ranges in force (no `differs`) ended and passes today's rules (scoring.rejudge: a check judged under
  older margins is judged again; one that failed only on its commanded or motor error is no good start
  either), but never a map in the lineage of a map that failed for its map (`lineage`: its parent, the
  map in force when it was measured (`parent_info`), that map's parent, and so on), nor the failed maps
  themselves, nor a map measured from one of them, directly or through others (its knots came from it:
  P8 and P9, measured from P7 and P8, after P7 failed). Where a lineage cannot be told (no
  start_from, no usable calibration archive), the newest successful measurement before the map it
  stops at stands in for its parent, and is excluded with its own lineage (`traced`);
- else the defaults, the root of every lineage and the last resort: the model's ranges for the hand's
  hardware version, no map (`defaults_doc`), what a hand has in force before its first measurement.

"Newest" is by a map's newest check (a map checked again later comes first), as the console
measures and checks in one go. The operator may choose the model's ranges even when a good map exists
(`choose(model_ranges=True)`). Each start records the maps passed over and why (`excluded`: the
failed map, the lineages, the descendants, then each map before the start that is not good), the
failed map's parent and lineage, and who chose it.

`put_in_force` makes that the hand's joint_ranges.yaml, chosen now (orca_core.hand_units: it beats the
board's version at the next connect, and the chain has just written the failed map to the board), after
keeping the file it replaces in the hand's archive (archive/joint_ranges/). The hand must reconnect for it
to take effect; `in_force` says whether the hand's files now put it in force. The re-measure's run.yaml
records it (`start_from`, from START_FROM_ENV), and the run's own archive of its calibration holds the
ranges it was taken with. When the re-measure succeeds its own ranges replace these; when it does not,
these stay in force (never the failed map) and the archive holds the one they replaced.

`failed_in_a_row` counts the maps that failed their check for the map one after another through
re-measures; at FAILED_IN_A_ROW_SET_ASIDE the hand is set aside. A check that failed only on its
commanded or motor error (scoring.SET_ASIDE) or for too few poses never counts.
"""

from __future__ import annotations

import json
import os
import re
from pathlib import Path

from orca_core import hand_store, hand_units
from orca_core.utils.utils import read_yaml, write_bytes_atomic

from hand_study import paths

GOOD = "good_map"
DEFAULTS = "defaults"
START_FROM_ENV = "STUDY_START_FROM"     # JSON of `put_in_force`'s record: the run records it in run.yaml
ARCHIVE_SECTION = "joint_ranges"        # the hand's archive/<section>/ keeps each file a re-measure replaced
FAILED_IN_A_ROW_SET_ASIDE = 2           # this many maps in a row failed their check for the map: set the hand aside
RUN_IN_SOURCE = re.compile(r"camera rig [^,\s]+, run (\d{8}-\d{6})\b")   # hardstops.measured_by, from its start


def _rh():
    from hand_study import run_hand
    return run_hand


def judged(check_run: Path) -> dict | None:
    """A camera check that ended (its run.yaml says how: run_hand.finish) with its numbers, judged by
    today's rules (scoring.rejudge); None while it runs, or when it computed nothing."""
    from hand_study import scoring
    info = paths.run_info(check_run)
    res = paths.read_json(check_run / "proposed" / "check.json")
    if "successful" not in info or not isinstance(res, dict) or not res.get("joints"):
        return None
    return scoring.rejudge(res)


def checks_of(hand_id: str, rig_id: str | None = None) -> list[tuple[Path, Path, dict]]:
    """Every camera check of the hand on this rig that ended with numbers and had the measured ranges in
    force (no `differs`), newest first: (check run, measurement checked, judged result)."""
    return checks_in(_rh().hand_runs(hand_id, rig_id))


def checks_in(runs, judge=judged) -> list[tuple[Path, Path, dict]]:
    """checks_of over `runs`, run folders newest first (any rig's); `judge` stands in for `judged`."""
    rh = _rh()
    out = []
    for run in runs:
        if not rh.is_check(run):
            continue
        res = judge(run)
        of = paths.run_info(run).get("check_of") or (res or {}).get("of")
        if res is None or res.get("differs") or not of:
            continue
        out.append((run, Path(of), res))
    return out


def maps_of(hand_id: str, rig_id: str | None = None) -> dict[str, tuple[Path, dict]]:
    """Every checked measurement of the hand on this rig by its run name, with its newest check (as
    checks_of), the map of the newest check first."""
    return maps_in(checks_of(hand_id, rig_id))


def maps_in(checks) -> dict[str, tuple[Path, dict]]:
    """maps_of over `checks` (checks_of's or checks_in's)."""
    out: dict[str, tuple[Path, dict]] = {}
    for check, of, res in checks:
        out.setdefault(of.name, (check, res))
    return out


def good(res: dict) -> bool:
    return res["verdict"]["state"] != "fail"


def map_failed(res: dict) -> bool:
    """Whether a judged check failed for its map (scoring.check_verdict's map_fail: a joint over its
    limit; an older verdict's action "remeasure")."""
    v = res["verdict"]
    return bool(v.get("map_fail", v.get("action") == "remeasure"))


ROOT = "root"           # parent_info: the model's ranges were in force (no parent)
UNKNOWN = "unknown"     # parent_info: what was in force cannot be told


def parent_info(measured: Path | str) -> tuple[str | None, str]:
    """The map in force when `measured` was measured (its parent) and how that is known: (run name,
    "start_from") the map its run.yaml's start_from put in force (a re-measure); (run name, "archive")
    the run that measured the joint_ranges.yaml its calibration archive holds (calib_q<run>: the hand's
    files as the measurement began, night.calibrate), its source as hardstops.measured_by writes it
    ("camera rig <rig>, run <run>, ...") and its ranges those the archive's hand_map.yaml says were in
    force; (None, ROOT) the model's ranges were in force (a re-measure from them, a file of them, or
    hand_map.yaml's joint_ranges "model"); (None, UNKNOWN) it cannot be told (no archive of its own,
    the board's ranges were in force, a source that names no run or the run itself, a file that cannot
    be read)."""
    measured = Path(measured)
    start = paths.run_info(measured).get("start_from")
    if isinstance(start, dict) and start.get("kind") == DEFAULTS:
        return None, ROOT
    if isinstance(start, dict) and start.get("kind") == GOOD and start.get("run"):
        return Path(str(start["run"])).name, "start_from"
    calib = measured / f"calib_q{measured.name}"           # its own archive only (run_hand: --run q<run>)
    f, m = calib / hand_store.JOINT_RANGES_FILE, calib / "hand_map.yaml"
    try:
        doc = (read_yaml(str(f)) or {}) if f.is_file() else {}
        held = (read_yaml(str(m)) or {}) if m.is_file() else {}
        doc, held = (doc if isinstance(doc, dict) else {}), (held if isinstance(held, dict) else {})
        if held.get("joint_ranges") == "model":
            return None, ROOT
        if not doc or not _was_in_force(doc, held):
            return None, UNKNOWN
        source = str(doc.get("source") or "")
        if source.startswith("model ranges"):          # defaults_doc's, put in force for a re-measure
            return None, ROOT
        found = RUN_IN_SOURCE.match(source)
    except Exception:                                  # a file that cannot be read or makes no sense
        return None, UNKNOWN
    if not found or found.group(1) == measured.name:
        return None, UNKNOWN
    return found.group(1), "archive"


def parent_of(measured: Path | str) -> str | None:
    """The run name of `measured`'s parent (parent_info), None when there is none or it cannot be told."""
    return parent_info(measured)[0]


def lineage(hand_id: str, rig_id: str | None, measured: Path | str) -> tuple[list[str], str | None]:
    """The lineage of a measurement of the hand on this rig: its parent, the parent's parent and so on
    (parent_info), nearest first; and the run where it could not be told (None: it ends at the model's
    ranges, at a run not on this rig, or at a loop)."""
    runs = _rh().runs_dir(hand_id, rig_id)
    out: list[str] = []
    cur = Path(measured).name
    seen = {cur}
    while (runs / cur / paths.RUN_FILE).is_file():
        parent, how = parent_info(runs / cur)
        if how == UNKNOWN:
            return out, cur
        if parent is None or parent in seen:
            break
        out.append(parent)
        seen.add(parent)
        cur = parent
    return out, None


def traced(hand_id: str, rig_id: str | None, measured: Path | str) -> list[tuple[str, str | None]]:
    """The lineage of a measurement with stand-ins (Diego, 4 Dec): where `lineage` stops at a run whose
    parent cannot be told, the newest successful measurement before that run is taken as its parent and
    its own lineage followed on. [(run, the run it stands in for the parent of, or None)], nearest first."""
    out: list[tuple[str, str | None]] = []
    cur = Path(measured).name
    seen = {cur}
    while True:
        line, lost = lineage(hand_id, rig_id, cur)
        for anc in line:
            if anc in seen:
                return out
            seen.add(anc)
            out.append((anc, None))
        guess = newest_successful_before(hand_id, rig_id, lost) if lost else None
        if not guess or guess in seen:
            return out
        seen.add(guess)
        out.append((guess, lost))
        cur = guess


def newest_successful_before(hand_id: str, rig_id: str | None, name: str) -> str | None:
    """The run name of the hand's newest successful measurement on this rig measured before `name`."""
    rh = _rh()
    return next((d.name for d in rh.hand_runs(hand_id, rig_id)
                 if d.name < name and not rh.is_check(d) and rh.outcome(d)["successful"]), None)


def _was_in_force(doc: dict, held: dict) -> bool:
    """Whether a joint_ranges.yaml's ranges are those a calibration archive's hand_map.yaml (night.archive_hand:
    each joint's range in force, at one decimal) says were in force; True when it says nothing."""
    joints = held.get("joints") if isinstance(held, dict) else None
    if not isinstance(joints, dict):
        return True
    for j, r in (doc.get("joint_roms") or {}).items():
        rom = (joints.get(j) or {}).get("rom") if isinstance(joints.get(j), dict) else None
        if rom is not None and any(abs(float(a) - float(b)) > 0.051 for a, b in zip(r, rom)):
            return False
    return True


def _unusable(measured: Path, hand_id: str, res: dict) -> str | None:
    """Why a checked measurement is not a good map to start from (its newest check judged `res`), None
    when it is one."""
    if not good(res):
        lines = res["verdict"].get("fail") or []
        return "its newest check fails today's rules" + (f" ({lines[0]})" if lines else "")
    if not (measured / "proposed" / hand_store.JOINT_RANGES_FILE).is_file():
        return "it staged no joint_ranges.yaml"
    if paths.run_info(measured).get("hand") != hand_id:
        return "its run.yaml names another hand"
    if not _rh().outcome(measured)["successful"]:
        return "its measurement did not succeed"
    return None


def _scan(hand_id: str, rig_id: str | None, skip: dict[str, str]) -> tuple[dict | None, list[dict]]:
    """The newest good map of the hand on this rig not in `skip` ({run name: why}), and every map
    passed over before it with why ({run, why}; `skip`'s first, in its order)."""
    rh = _rh()
    excluded = [{"run": k, "why": v} for k, v in skip.items()]
    for key, (check, res) in maps_of(hand_id, rig_id).items():
        if key in skip:
            continue
        measured = rh.runs_dir(hand_id, rig_id) / key
        why = _unusable(measured, hand_id, res)
        if why:
            excluded.append({"run": key, "why": why})
            continue
        return ({"kind": GOOD, "run": str(measured), "check": str(check),
                 "measured": paths.run_info(measured).get("started"), "checked": paths.run_info(check).get("started"),
                 "verdict": res["verdict"]["state"]}, excluded)
    return None, excluded


def last_good_map(hand_id: str, rig_id: str | None = None, exclude=None) -> dict | None:
    """The hand's newest good map on this rig (by its newest check, as maps_of): a successful
    measurement (run_hand.outcome) with its staged joint_ranges.yaml whose newest check passes today's
    rules; `exclude`: a measurement (or several) never taken. None when there is none."""
    items = [exclude] if isinstance(exclude, (str, Path)) else list(exclude or ())
    found, _ = _scan(hand_id, rig_id, {Path(str(e)).name: "excluded" for e in items})
    return found


def choose(hand_id: str, rig_id: str | None = None, failed: Path | str | None = None,
           model_ranges: bool = False) -> dict:
    """What a re-measure of the hand starts from after `failed`'s check failed for its map: the newest
    good map in the lineage (`lineage`) of neither `failed` nor any other map of the hand whose newest
    check failed for its map (P7 failed: P6, P5, ... are out, and stay out once a re-measure of P7 fails
    too), nor measured from one of them, directly or through others (P8 and P9 after P7); where a
    lineage cannot be told, the newest successful measurement before the run it stops at stands in for
    that run's parent and is out too, with its own lineage (`traced`). Else the defaults (the model's
    ranges, the root); with `model_ranges` the defaults whatever good map there is (the operator's
    choice). The record: `kind`, `run` and `check` (a good map's), `why` in a few words, `parent` and
    `lineage` (the failed map's), `excluded` every map passed over ({run, why}: the failed map, the
    lineages and the stand-ins for what cannot be told, the descendants, each newer map that is not
    good, and with `model_ranges` the good map), `chosen_by` "operator" or "rule"."""
    failed_name = Path(str(failed)).name if failed else None
    skip = {failed_name: "its check just failed"} if failed_name else {}
    failed_maps = [failed_name] if failed_name else []
    failed_maps += [k for k, (_, res) in maps_of(hand_id, rig_id).items() if k != failed_name and map_failed(res)]
    lines: dict[str, list[tuple[str, str | None]]] = {}
    for name in failed_maps:
        whose = "whose check just failed" if name == failed_name else "whose check failed for its map"
        lines[name] = traced(hand_id, rig_id, name)
        for i, (anc, for_) in enumerate(lines[name]):
            back = "its parent" if i == 0 else f"{i + 1} maps back"
            skip.setdefault(anc, f"in the lineage of {name} ({back}), {whose}: it may have passed on its faults"
                            if for_ is None else
                            f"in the lineage of {name} ({back}), {whose}: the newest successful measurement before "
                            f"{for_}, whose parent cannot be told, taken as that parent")
    # its descendants too: a map measured from a failed map, directly or through others, has its knots
    failed_set = set(failed_maps)
    for name in maps_of(hand_id, rig_id):
        if name in skip or name in failed_set:          # a failed map: its own check says why (_scan)
            continue
        line = traced(hand_id, rig_id, name)
        hit = next((i for i, (anc, _) in enumerate(line) if anc in failed_set), None)
        if hit is not None:
            whose = "whose check just failed" if line[hit][0] == failed_name else "whose check failed for its map"
            how = "directly" if hit == 0 else f"{hit + 1} maps down"
            told = next((for_ for _, for_ in line[:hit + 1] if for_), None)     # a stand-in on the way
            skip[name] = (f"measured from {line[hit][0]} ({how}), {whose}: it inherited its faults" if told is None
                          else f"taken as measured from {line[hit][0]} ({how}), {whose}: the parent of {told} cannot "
                               "be told, the newest successful measurement before it stands in")
    mine = lines.get(failed_name) or []
    parent = mine[0][0] if mine and mine[0][1] is None else None
    found, excluded = _scan(hand_id, rig_id, skip)
    common = {"parent": parent, "lineage": [a for a, _ in mine],
              "failed": str(failed) if failed else None,
              "chosen_by": "operator" if model_ranges else "rule"}
    if found and not model_ranges:
        return {**found, **common, "excluded": excluded,
                "why": f"the newest map of {hand_id} whose check passes, in no failed map's lineage nor measured "
                       f"from one ({Path(found['run']).name})"}
    if found:
        excluded = [*excluded, {"run": Path(found["run"]).name, "why": "the operator chose the model's ranges"}]
        why = f"the operator chose the model's ranges over the good map {Path(found['run']).name}"
    else:
        why = (f"no map of {hand_id} on this rig is left to start from (each is a failed map, in the lineage of "
               "one, measured from one, or not good: see excluded): the model's ranges, the root, as before a "
               "first measurement")
    return {"kind": DEFAULTS, "run": None, "check": None, **common, "excluded": excluded, "why": why}


def failed_in_a_row(hand_id: str, rig_id: str | None = None) -> int:
    """How many maps of the hand failed their check for the map one after another (today's rules,
    map_failed: a joint over its limit), counted from the map of
    the hand's newest check back through re-measures: 1 when its newest check failed for its map, 2
    when that map was a re-measure (its run.yaml's start_from) after a map whose newest check failed for
    its map too, and so on. A pass, a check that failed for another reason only (the commanded or the
    motor error too high, too few poses), or a map that was not a re-measure ends the count. A map
    checked twice counts once, by its newest check."""
    maps = maps_of(hand_id, rig_id)
    runs = _rh().runs_dir(hand_id, rig_id)
    return len(failed_row(maps, lambda name: paths.run_info(runs / name).get("start_from"), next(iter(maps), None)))


def failed_row(maps: dict[str, tuple[Path, dict]], start_of, name: str | None) -> list[str]:
    """failed_in_a_row's maps from `name` back, newest first, over `maps` (maps_of's or maps_in's);
    `start_of(name)` is that map's run.yaml start_from."""
    names = list(maps)
    row: list[str] = []
    while name in maps and name not in row:
        if not map_failed(maps[name][1]):
            break
        row.append(name)
        start = start_of(name)
        if not isinstance(start, dict):
            break                              # not a re-measure: the failures before it are another story
        if start.get("failed"):
            name = Path(str(start["failed"])).name         # the map whose failed check it re-measured
        else:                                  # a record without it: the map checked before this one
            later = names[names.index(name) + 1:]
            name = later[0] if later else None
    return row


def defaults_doc(model: str, hardware_version: int | None, why: str) -> dict:
    """A joint_ranges.yaml with the model's ranges for the hardware version (no map): the frame a hand
    has before its first measurement, written as a file so it beats the board's ranges."""
    from hand_study.mapping import orca_core_config
    roms = orca_core_config(model, None, hardware_version).joint_roms_dict
    return {"joint_roms": {j: [float(r[0]), float(r[1])] for j, r in roms.items()},
            "source": f"model ranges ({model}), put in force for a re-measure: {why}"}


RECORDED = ("kind", "run", "check", "why", "measured", "checked", "parent", "lineage", "excluded", "chosen_by")


def put_in_force(hand_id: str, start: dict, model: str, hardware_version: int | None = None,
                 failed: str | None = None, folder: Path | str | None = None) -> dict:
    """Make `start` (`choose`) the hand's joint_ranges.yaml, chosen now, after keeping the file it
    replaces in the hand's archive. Returns the record (`start`'s RECORDED keys, `path`, `archived`,
    `at`, `ranges` the joints in force, `map` whether a joint map comes with them, `failed` the
    measurement it follows). `folder`: the connected hand's own (its hand_dir), else the hand store's
    for `hand_id`."""
    folder = Path(folder) if folder else hand_store.hand_dir(hand_id)
    if not folder.is_dir():
        raise ValueError(f"no hand {hand_id} on this computer ({folder})")
    path = folder / hand_store.JOINT_RANGES_FILE
    at = hand_units.later_than(_board_ranges_chosen(folder))      # after the board's (the failed map, just written)
    before = hand_store.read_doc(path, "joint_ranges") if path.is_file() else None
    archived = hand_store.archive_record(folder, ARCHIVE_SECTION, f"before-remeasure-{at}", {
        "file": before, "replaced_by": {k: start.get(k) for k in RECORDED}, "failed": failed, "at": at})
    if start["kind"] == GOOD:
        staged = Path(start["run"]) / "proposed" / hand_store.JOINT_RANGES_FILE
        write_bytes_atomic(str(path), staged.read_bytes())
    elif start["kind"] == DEFAULTS:
        hand_store.write_doc(path, defaults_doc(model, hardware_version, start.get("why") or ""))
    else:
        raise ValueError(f"unknown start {start.get('kind')!r}")
    hand_units.choose_joint_ranges(str(folder), hand_units.HOW_RESTORED, at=at)
    from hand_study.mapping import orca_core_config
    doc = hand_store.read_joint_ranges(folder, orca_core_config(model).joint_ids)   # as orca_core applies it
    return {**{k: start.get(k) for k in RECORDED},
            "path": str(path), "archived": str(archived), "at": at, "failed": failed,
            "ranges": sorted(doc.get("joint_roms") or {}), "map": bool(doc.get("joint_map")), "digest": content(doc)}


def _board_ranges_chosen(folder: Path) -> str | None:
    """When the board's ranges (its store as last read, board.bin) were chosen, None without any."""
    from orca_core import board_store
    try:
        store = board_store.unpack((folder / hand_store.BOARD_STORE_FILE).read_bytes())
    except (OSError, board_store.BoardStoreError):
        return None
    choices = hand_store.read_hand(folder).get(hand_units.BOARD_CHOICES_KEY)
    board = hand_units.board_versions(store, choices if isinstance(choices, dict) else {})[hand_units.RANGES]
    return board.chosen_at if board is not None else None


def content(doc: dict | None) -> str:
    """A fingerprint of a joint-ranges document's ranges and map (what goes into force)."""
    doc = doc or {}
    return hand_units.digest({"joint_roms": doc.get("joint_roms") or {}, "joint_map": doc.get("joint_map")})


def in_force(hand_id: str, model: str, record: dict, folder: Path | str | None = None) -> str | None:
    """Why the hand's files do not put `record`'s ranges in force (orca_core.hand_units, as at
    connect: the file chosen later than the board's), or None when they do."""
    from hand_study.mapping import orca_core_config
    folder = Path(folder) if folder else hand_store.hand_dir(hand_id)
    held = hand_units.stored_in_force(folder, orca_core_config(model).joint_ids)["ranges"]
    if held["in_force"] != hand_units.COMPUTER:
        return f"the hand's ranges in force are the {held['in_force'] or 'model'}'s, not its file's"
    if content(held["doc"]) != record.get("digest"):
        return "the hand's joint_ranges.yaml is not the one put in force"
    return None


def from_env() -> dict | None:
    """The record a re-measure was started with (START_FROM_ENV), None for a plain run."""
    raw = os.environ.get(START_FROM_ENV)
    if not raw:
        return None
    try:
        doc = json.loads(raw)
    except ValueError:
        return {"unreadable": raw[:200]}
    return doc if isinstance(doc, dict) else None
