"""Remote solving: the rig computer (the Raspberry Pi) takes a hand run's photos, a Mac solves them.

The Pi has no GPU: with ``STUDY_SOLVE=remote`` in the console's environment, a hand run starts no
solve workers of its own (run_hand) and its run.yaml says ``solve: remote``. A worker on the
assembler's Mac (hand_study.remote_worker, ``orca-rig-worker --pi orca-pi.local``) connects over SSH
with the assembler's own key and, every few seconds:

1. ``jobs``: asks for the work (this module's CLI, run on the Pi through SSH): every remote run with
   poses to solve, each pose's input files (meta.json and the photos) with their size and sha256,
   and the run's small files the solve reads. The poses are leased to that worker for LEASE_S
   (renewed at each call while unsolved), so two Macs never solve the same pose; a worker that goes
   away loses its leases and another one, or itself later, takes them up again. A session whose
   mount is still pending (the baseline not solved yet) is not handed out: its solve needs it.
2. pulls the poses with rsync (Mac -> Pi), checks every file against its sha256 and solves them
   with the solver and mask code the console's own workers run (hand_study.worker);
3. pushes est.json and views.npz (or est.json.error) with rsync into ``<ORCA_HOME>/remote/incoming/
   <worker>/`` and calls ``accept`` with their sha256 and the inputs digest it solved: the Pi checks
   both (a pose taken again since is "stale", a file that did not arrive whole is "corrupt") and
   moves the files into the pose's folder, est.json last (os.replace: the night sees it whole or
   not at all), recording who solved it on which photos in the pose's remote.json. A result that is
   already there is a "duplicate" and changes nothing: every step can be repeated after a crash.
4. once the run has ended and every pose is settled (`archive`): pulls the whole run folder
   without the photos (its fits, logs) and calls ``archived``: the Pi then deletes the run's photos
   (`cleanup`), only those of poses a worker confirmed by checksum, and keeps every small file.

The Pi keeps the work queued while no Mac is connected (the run goes on taking photos; its night
waits for the solves before it fits, hand_study.night) and the console says so (`run_status`).
Nothing here touches hardware. All paths sent over the wire are relative to ORCA_HOME and are
checked to stay inside a remote run.

    python -m hand_study.remote jobs --worker NAME [--want 6] [--lanes 2] [--host H] [--code C]
    python -m hand_study.remote accept --worker NAME < results.json
    python -m hand_study.remote archived --worker NAME --run RUN
    python -m hand_study.remote retry --run RUN          # its failed poses solved again
    python -m hand_study.remote cleanup | status [--run RUN] | free
"""

from __future__ import annotations

import argparse
import contextlib
import hashlib
import json
import os
import shutil
import socket
import sys
import time
from pathlib import Path

from orca_core import hand_store
from orca_core.utils.utils import read_yaml

from hand_study import paths

SOLVE_ENV = "STUDY_SOLVE"       # "remote": the poses are solved by a Mac worker, not on this computer
REMOTE = "remote"
RUN_KEY = "solve"                # run.yaml: "remote" for a run whose poses a Mac solves
SOLVER_ENV_KEY = "solver_env"    # run.yaml: the STUDY_* settings the solve must use (the console's)
CODE_KEY = "code"                # run.yaml: the rig code's version the run was taken with (ORCA_RIG_CODE)
CODE_ENV = "ORCA_RIG_CODE"       # the deployed code's orca_core commit (the Pi's launcher reads it from ...)
DEPLOYED_ENV = "ORCA_RIG_DEPLOYED"  # ... ~/rig/DEPLOYED, which deploy.sh writes: read again at each run
MIN_FREE_ENV = "ORCA_MIN_FREE_GB"
MIN_FREE_GB = 10.0               # a run is not started with less free (the photos wait for a Mac): the
                                 # night aborts every pose below hw.MIN_FREE_GB (8 GB)

STATE_DIR = "remote"             # <ORCA_HOME>/remote: workers/, leases/, incoming/
INPUTS = "inputs.json"           # a pose's input files (meta.json + photos): size and sha256, once taken
ACCEPTED = "remote.json"         # a pose's result as accepted: worker, time, inputs digest, result sha256
RUN_STATE = "remote_run.json"    # a run's archive by a worker, its photos deleted
RESULTS = ("est.json", "views.npz")
ERROR = "est.json.error"
PHOTO_SUFFIX = ".jpg"
LEASE_S = 900.0                  # a pose leased to a worker this long (renewed by its jobs calls)
RENEW_S = LEASE_S / 5            # a lease is written again only once this old (the SD card)
SEEN_S = 180.0                   # a worker heard from within this is connected (a long pull is silent)
BEAT_S = 30.0                    # a worker's heartbeat file is written again at most this often (same info)
ALL = "*"                        # a worker's refusal of every run (it cannot solve at all: disk, masker)
BOOT_ID = Path("/proc/sys/kernel/random/boot_id")
WANT = 6                         # poses a worker holds at once (unsolved), by default
# The env of the console's run the solve depends on (estimate, segment): not the run's own paths.
SOLVER_ENV_SKIP = ("STUDY_RUN", "STUDY_ROM_CONFIG", SOLVE_ENV, "STUDY_WORKERS", "STUDY_PROTOCOL")


class RemoteError(ValueError):
    """A request the Pi refuses (a path outside the remote runs, a malformed request)."""


def enabled(env=None) -> bool:
    """Whether this console's runs are solved by a Mac (STUDY_SOLVE=remote)."""
    return (env if env is not None else os.environ).get(SOLVE_ENV, "").strip().lower() == REMOTE


def solver_env(env=None) -> dict:
    """The STUDY_* settings of this process the solve reads (recorded in run.yaml for the Mac)."""
    env = env if env is not None else os.environ
    return {k: v for k, v in sorted(env.items()) if k.startswith("STUDY_") and k not in SOLVER_ENV_SKIP}


def code_version(env=None) -> str | None:
    """The deployed code's version (orca_core commit, "-dirty" with local changes): read from the
    DEPLOYED file now (a redeploy since the console started counts), else ORCA_RIG_CODE."""
    env = env if env is not None else os.environ
    try:
        for line in Path(env[DEPLOYED_ENV]).read_text().splitlines():
            if line.startswith(CODE_ENV + "="):
                return line.split("=", 1)[1].strip() or None
    except (KeyError, OSError):
        pass
    return env.get(CODE_ENV) or None


def same_commit(a: str | None, b: str | None) -> bool:
    """Two commits (full or abbreviated) that are the same. Not known on either side, or one with local
    changes ("-dirty"): not the same (nobody can tell what it holds)."""
    if not a or not b or "dirty" in str(a) or "dirty" in str(b):
        return False
    a, b = str(a).strip(), str(b).strip()
    n = min(len(a), len(b))
    return n >= 7 and a[:n] == b[:n]


def boot_id() -> str | None:
    """This computer's boot (Linux): a process id recorded under another boot is not this one."""
    try:
        return BOOT_ID.read_text().strip() or None
    except OSError:
        return None


@contextlib.contextmanager
def calls_lock(root: Path | None = None):
    """One call at a time on the remote state (jobs, accept, archived, retry, cleanup): two Macs never
    lease alike, a cleanup never races an archive."""
    import fcntl
    d = state_dir(root)
    d.mkdir(parents=True, exist_ok=True)
    with open(d / "calls.lock", "w") as f:
        fcntl.flock(f, fcntl.LOCK_EX)
        yield


def home() -> Path:
    return hand_store.orca_home()


def state_dir(root: Path | None = None) -> Path:
    return (root or home()) / STATE_DIR


def is_remote(run: Path) -> bool:
    return (read_yaml(Path(run) / "run.yaml") or {}).get(RUN_KEY) == REMOTE


# ---- files ---------------------------------------------------------------------------------------

def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def read_json(path: Path):
    """paths.read_json, None when missing or not whole yet."""
    return paths.read_json(path, missing=None)


def write_json(path: Path, data, mkdir: bool = True) -> None:
    """paths.write_json, its folder made. `mkdir` False: into a folder that exists (a pose's: never made
    again behind a retake that moved it away; FileNotFoundError instead)."""
    paths.write_json(path, data, mkdir=mkdir)


def digest(files: dict) -> str:
    """One sha256 for a set of {name: [size, sha256]}."""
    return hashlib.sha256("".join(f"{n}:{s}:{h}\n" for n, (s, h) in sorted(files.items())).encode()).hexdigest()


def input_names(pose: Path) -> list[str]:
    """A pose's inputs: its meta.json and its photos (collect writes the photos, then meta.json)."""
    return sorted(["meta.json", *(p.name for p in pose.glob(f"*{PHOTO_SUFFIX}"))])


def pose_inputs(pose: Path, cache: bool = True) -> dict | None:
    """{"files": {name: [size, sha256]}, "digest"} of a pose's inputs, None before its meta.json is
    written. Kept in the pose's inputs.json once computed; recomputed when the files on disk are not
    the ones it lists (names and sizes): photos taken again replace the whole folder (night.retake)."""
    pose = Path(pose)
    if not (pose / "meta.json").exists():
        return None
    names = input_names(pose)
    sizes = {n: (pose / n).stat().st_size for n in names}
    known = read_json(pose / INPUTS) if cache else None
    if known and {n: v[0] for n, v in known.get("files", {}).items()} == sizes:
        return known
    files = {n: [sizes[n], sha256(pose / n)] for n in names}
    out = {"files": files, "digest": digest(files)}
    if cache:
        try:
            write_json(pose / INPUTS, out, mkdir=False)
        except OSError:
            pass
    return out


def photos_of(pose: Path) -> list[Path]:
    return sorted(Path(pose).glob(f"*{PHOTO_SUFFIX}"))


# ---- runs and poses ------------------------------------------------------------------------------

def remote_runs(root: Path | None = None) -> list[Path]:
    """Every run under the rigs whose run.yaml says solve: remote, oldest first."""
    root = root or home()
    out = []
    for info in (root / "rigs").glob("*/runs/*/*/run.yaml"):
        doc = read_yaml(info) or {}
        if doc.get(RUN_KEY) == REMOTE:
            out.append((str(doc.get("started") or ""), info.parent))
    return [r for _, r in sorted(out)]


def rel(path: Path, root: Path | None = None) -> str:
    return Path(path).resolve().relative_to((root or home()).resolve()).as_posix()


def resolve_run(name: str, root: Path | None = None) -> Path:
    """A run folder from its path relative to ORCA_HOME: refused unless it is a remote run."""
    root = (root or home()).resolve()
    p = (root / name).resolve()
    parts = p.relative_to(root).parts if p.is_relative_to(root) else ()
    if len(parts) != 5 or parts[0] != "rigs" or parts[2] != "runs" or not is_remote(p):
        raise RemoteError(f"not a remote run: {name}")
    return p


def resolve_pose(name: str, root: Path | None = None) -> tuple[Path, Path]:
    """(run, pose folder) from a pose's path relative to ORCA_HOME (rigs/R/runs/H/RUN/sessions/S/configs/P)."""
    root = (root or home()).resolve()
    p = (root / name).resolve()
    parts = p.relative_to(root).parts if p.is_relative_to(root) else ()
    if len(parts) != 9 or parts[5] != "sessions" or parts[7] != "configs":
        raise RemoteError(f"not a pose: {name}")
    run = resolve_run(Path(*parts[:5]).as_posix(), root)
    return run, p


def sessions(run: Path) -> list[Path]:
    """The run's sessions in the night's order (its spec), else by name."""
    run = Path(run)
    tag = (read_yaml(run / "run.yaml") or {}).get("tag")
    spec = read_json(run / "night" / f"{tag}.json") if tag else None
    named = [Path(s) for s in (spec or {}).get("sessions") or []]
    found = sorted(p for p in (run / "sessions").glob("*") if (p / "plan.json").exists())
    order = {p.name: k for k, p in enumerate(named)}
    return sorted(found, key=lambda p: (order.get(p.name, len(order)), p.name))


def mount_pending(session: Path) -> bool:
    """Whether the session's plan still waits for the baseline's mount (an unreadable plan: as if)."""
    return (read_json(Path(session) / "plan.json") or {"mount": "pending"}).get("mount") == "pending"


def is_baseline(session: Path) -> bool:
    return Path(session).name.endswith("-N00-baseline")


def solved(pose: Path) -> bool:
    return (pose / "est.json").exists() or (pose / ERROR).exists()


def unsolved_poses(run: Path) -> list[tuple[Path, Path]]:
    """(session, pose) of every pose taken (meta.json) and not solved (no est.json nor its error)."""
    return [(s, d) for s in sessions(run) for d in sorted((s / "configs").glob("*"))
            if (d / "meta.json").exists() and not solved(d)]


def run_files(run: Path) -> list[str]:
    """The run's small files the solve reads, relative to the run: run.yaml, bench/ (its config),
    calib_*/ (the motor calibration), each session's plan.json (its mount)."""
    run = Path(run)
    out = ["run.yaml"]
    for sub in ("bench", *(p.name for p in sorted(run.glob("calib_*")) if p.is_dir())):
        out += sorted(p.relative_to(run).as_posix() for p in (run / sub).rglob("*") if p.is_file())
    out += [f"sessions/{s.name}/plan.json" for s in sessions(run)]
    return out


def rig_files(rig: Path) -> list[str]:
    """The rig's own files the solve reads (calibration.yaml, rig.yaml, ...), relative to ORCA_HOME."""
    return sorted(rel(p) for p in Path(rig).glob("*.yaml") if p.is_file())


RUNNER_MARKS = (b"hand_study.run_hand",)   # in the command line of the process that runs a hand run


def _alive(pid, boot: str | None = None) -> bool:
    """Whether process `pid` runs a hand run now: not when it was recorded under another boot
    (`boot`, boot_id) or, where /proc says, when that pid is another program (a pid used again)."""
    if boot and (now := boot_id()) and now != boot:
        return False
    try:
        os.kill(int(pid), 0)
    except PermissionError:
        pass
    except (OSError, TypeError, ValueError):
        return False
    try:
        cmd = Path(f"/proc/{int(pid)}/cmdline").read_bytes()
    except OSError:
        return True                               # no /proc (macOS), or it just ended: kill said alive
    return any(m in cmd for m in RUNNER_MARKS)


def ended(run: Path) -> bool:
    """The run is over: its verdict is in run.yaml, or the run_hand process running it is gone (a Stop,
    an E-STOP, the service restarted, a power cut: killed before it could write one). A remote run
    always has its runner_pid and runner_boot (run_hand.go writes them with solve: remote)."""
    doc = read_yaml(Path(run) / "run.yaml") or {}
    if doc.get("ended"):
        return True
    pid = doc.get("runner_pid")
    return bool(pid) and not _alive(pid, doc.get("runner_boot"))


def open_poses(run: Path) -> list[tuple[Path, Path]]:
    """The poses a worker may still solve: unsolved_poses, but once the run is over not those of a
    session whose mount never came (a mount stop, a run stopped before its baseline was solved): no
    one will ever solve them, they are archived with their photos instead."""
    todo = unsolved_poses(run)
    return [(s, d) for s, d in todo if not mount_pending(s)] if todo and ended(run) else todo


def settled(run: Path) -> bool:
    """The run is over and every pose it took that can be solved is (or failed): nothing left for a worker."""
    return ended(run) and not open_poses(run)


# ---- workers and leases --------------------------------------------------------------------------

def _safe(name: str) -> str:
    keep = "".join(c if c.isalnum() or c in "-_." else "_" for c in str(name))[:80]
    if not keep.strip("._"):
        raise RemoteError(f"bad worker name {name!r}")
    return keep


def heartbeat(worker: str, info: dict, root: Path | None = None, now: float | None = None) -> dict:
    """The worker's info and when it was seen: written when the info changed or every BEAT_S."""
    now = now or time.time()
    path = state_dir(root) / "workers" / f"{_safe(worker)}.json"
    doc = {**{k: v for k, v in info.items() if v is not None}, "name": worker, "seen": now}
    old = read_json(path) or {}
    if {k: v for k, v in old.items() if k != "seen"} != {k: v for k, v in doc.items() if k != "seen"} \
            or now - float(old.get("seen") or 0) >= BEAT_S:
        write_json(path, doc)
    return doc


def workers(root: Path | None = None, now: float | None = None) -> list[dict]:
    """Every worker that ever called, newest first, with `seen_s` and `connected` (heard within SEEN_S)."""
    now = now or time.time()
    out = []
    for f in (state_dir(root) / "workers").glob("*.json"):
        w = read_json(f)
        if w:
            seen_s = max(0.0, now - float(w.get("seen") or 0))
            out.append({**w, "seen_s": round(seen_s, 1), "connected": seen_s <= SEEN_S})
    return sorted(out, key=lambda w: w["seen_s"])


def _lease_path(pose_rel: str, root: Path | None) -> Path:
    return state_dir(root) / "leases" / (hashlib.sha1(pose_rel.encode()).hexdigest() + ".json")


def lease_of(pose_rel: str, root: Path | None = None, now: float | None = None) -> dict | None:
    """The live lease of a pose, None when it has none or it ran out."""
    doc = read_json(_lease_path(pose_rel, root))
    if doc and float(doc.get("until") or 0) > (now or time.time()):
        return doc
    return None


def _lease(pose_rel: str, worker: str, digest_: str, root: Path | None, now: float,
           held: dict | None = None) -> None:
    """Lease (or renew) a pose to `worker`; a lease of its own on the same photos is written again
    only once RENEW_S old (fewer writes on the SD card)."""
    if held and held.get("worker") == worker and held.get("digest") == digest_ \
            and now - float(held.get("t") or 0) < RENEW_S:
        return
    write_json(_lease_path(pose_rel, root), {"pose": pose_rel, "worker": worker, "digest": digest_,
                                             "until": now + LEASE_S, "t": now})


def _unlease(pose_rel: str, root: Path | None) -> None:
    _lease_path(pose_rel, root).unlink(missing_ok=True)


# ---- the worker's calls --------------------------------------------------------------------------

def jobs(worker: str, want: int = WANT, info: dict | None = None, root: Path | None = None,
         now: float | None = None) -> dict:
    """The work for `worker` (its heartbeat recorded): every remote run not yet archived, with its
    poses leased to this worker (its live leases renewed, new ones added in order, baselines of every
    run first, up to `want` unsolved), the run's small files, the rig's files, and whether the run
    is ready to be archived. Poses of a session whose mount is pending are counted, not handed out."""
    root = root or home()
    now = now or time.time()
    heartbeat(worker, info or {}, root, now)
    # Its push goes there: GNU rsync (the Pi's, the receiver) makes only the last folder of a target.
    (state_dir(root) / "incoming" / _safe(worker)).mkdir(parents=True, exist_ok=True)
    refused = set((info or {}).get("refuse") or [])      # runs it cannot solve (another checkout; ALL: none)
    runs, rigs, candidates = [], {}, []
    for run in remote_runs(root):
        doc = read_yaml(run / "run.yaml") or {}
        state = read_json(run / RUN_STATE) or {}
        archived = state.get("archived")
        todo, over = open_poses(run), ended(run)
        if archived and not todo:
            continue
        if archived:                             # resumed, or its failed poses retried: archived again later
            state.setdefault("archived_before", []).append(state.pop("archived"))
            write_json(run / RUN_STATE, state)
            archived = None
        rig = run.parents[2]
        rigs[rig.name] = rig_files(rig)
        name = rel(run, root)
        r = {"run": name, "rig": rig.name, "hand": doc.get("hand"), "model": doc.get("model"),
             "tag": doc.get("tag"), "started": doc.get("started"), "ended": over,
             SOLVER_ENV_KEY: doc.get(SOLVER_ENV_KEY) or {}, "orcahand_description": doc.get("orcahand_description"),
             CODE_KEY: doc.get(CODE_KEY), "files": run_files(run), "poses": [],
             "queued": len(todo), "waiting_mount": sum(mount_pending(s) for s, _ in todo),
             "archive": over and not todo and not archived}
        runs.append(r)
        for s, d in todo:
            if name in refused or ALL in refused:   # its leases on this run go: another Mac may take them
                if (lease_of(rel(d, root), root, now) or {}).get("worker") == worker:
                    _unlease(rel(d, root), root)
            elif not mount_pending(s):
                candidates.append((not is_baseline(s), len(runs) - 1, r, d))
    mine = 0
    order = sorted(candidates, key=lambda c: (c[0], c[1]))
    leases = {id(c): lease_of(rel(c[3], root), root, now) for c in order}
    held = [c for c in order if (leases[id(c)] or {}).get("worker") == worker]
    fresh = [c for c in order if leases[id(c)] is None]
    for c in held + fresh:
        _, _, r, d = c
        if mine >= max(int(want), 0):
            break
        inputs = pose_inputs(d)
        if inputs is None:
            continue
        name = rel(d, root)
        _lease(name, worker, inputs["digest"], root, now, leases[id(c)])
        r["poses"].append({"pose": name, "digest": inputs["digest"], "files": inputs["files"],
                           "baseline": is_baseline(d.parents[1])})
        mine += 1
    return {"pi": {"host": socket.gethostname(), "home": str(root.resolve()), "time": now,
                   CODE_KEY: code_version()},
            "rigs": rigs, "runs": runs}


def solver_mismatch(run_doc: dict, solver: dict) -> str | None:
    """Why results from `solver` (the worker's code, orcahand_description and whether it was told to
    take any) do not belong to a run taken as `run_doc` (its run.yaml), or None."""
    for key, label, anyway in ((CODE_KEY, "rig code", "any_code"),
                               ("orcahand_description", "orcahand_description", "any_description")):
        if not solver.get(anyway) and not same_commit(run_doc.get(key), solver.get(key)):
            return (f"solved with {label} {str(solver.get(key))[:12]}, the run was taken with "
                    f"{str(run_doc.get(key))[:12]}")
    return None


def accept(worker: str, items: list[dict], root: Path | None = None, now: float | None = None,
           solver: dict | None = None) -> list[dict]:
    """Take the results `worker` pushed into remote/incoming/<worker>/<pose>/: each item
    {"pose", "inputs": the digest it solved, "files": {name: sha256}} (est.json and views.npz, or
    est.json.error); `solver`: what solved them (code, orcahand_description, package versions, the
    --any-* overrides), recorded in the pose's remote.json and checked against the run's run.yaml.
    Per item {"pose", "state"}: accepted, duplicate (a result is there already: kept as it is; a
    good one replaces a failed one), stale (the pose's photos are not the ones solved: taken again
    since), corrupt (a file missing or not matching its sha256: push it again), or refused (not a
    pose of a remote run, or solved with other code than the run's). Idempotent; the incoming copy
    is removed once settled (not when corrupt)."""
    root = root or home()
    now = now or time.time()
    solver = dict(solver or {})
    inbox = state_dir(root) / "incoming" / _safe(worker)
    out = []
    for it in items:
        name = str(it.get("pose") or "")
        try:
            run, pose = resolve_pose(name, root)
        except RemoteError as e:
            out.append({"pose": name, "state": "refused", "why": str(e)})
            continue
        staged = inbox / rel(pose, root)
        files = {str(k): str(v) for k, v in (it.get("files") or {}).items()}
        mismatch = solver_mismatch(read_yaml(run / "run.yaml") or {}, solver)
        if mismatch or not files or not (set(files) <= {*RESULTS, ERROR}) or ("est.json" in files) == (ERROR in files):
            shutil.rmtree(staged, ignore_errors=True)
            out.append({"pose": name, "state": "refused", "why": mismatch or f"bad result files {sorted(files)}"})
            continue
        inputs = pose_inputs(pose)
        failed_here = (pose / ERROR).exists() and not (pose / "est.json").exists()
        if inputs is None or inputs["digest"] != it.get("inputs"):
            state, why = "stale", "the pose's photos are not the ones solved (taken again since)"
        elif solved(pose) and not (failed_here and "est.json" in files):
            state, why = "duplicate", None
        else:
            bad = [n for n, h in files.items() if not (staged / n).is_file() or sha256(staged / n) != h]
            if bad:
                out.append({"pose": name, "state": "corrupt", "why": f"not as pushed: {', '.join(bad)}"})
                continue
            # The night may have moved the pose away to take it again (night.retake) meanwhile: its
            # photos read again from the files, and nothing is written into a folder made anew.
            again = pose_inputs(pose, cache=False)
            try:
                if again is None or again["digest"] != it.get("inputs"):
                    raise FileNotFoundError(pose)
                write_json(pose / ACCEPTED, {"worker": worker, "t": now, "inputs": inputs["digest"],
                                             "files": files, "photos": sorted(inputs["files"]),
                                             "solver": solver, **({"replaced": ERROR} if failed_here else {})},
                           mkdir=False)
                last = "est.json" if "est.json" in files else ERROR
                for n in sorted(files, key=lambda n: n == last):      # est.json (or its error) last
                    os.replace(staged / n, pose / n)
                if failed_here and (pose / "est.json").exists():     # a good result in place of a failed one
                    os.replace(pose / ERROR, pose / f"{ERROR}.replaced-{int(now)}")
                state, why = "accepted", None
            except FileNotFoundError:
                state, why = "stale", "the pose was taken again while its result came in"
        shutil.rmtree(staged, ignore_errors=True)
        _unlease(name, root)
        out.append({"pose": name, "state": state, **({"why": why} if why else {})})
    return out


def retry(run_name: str, root: Path | None = None, now: float | None = None) -> dict:
    """The run's failed poses (est.json.error, no est.json) solved again: their error set aside
    (est.json.error.retried-<time>), so they are queued and leased again (the Mac that failed them
    takes them up as new). A pose whose photos are gone from here (the run archived) is not: the Mac
    that archived it holds them. {"retried": [...], "without_photos": [...]}."""
    root = root or home()
    run = resolve_run(run_name, root)
    now = now or time.time()
    out: dict = {"retried": [], "without_photos": []}
    for s in sessions(run):
        for d in sorted((s / "configs").glob("*")):
            if not (d / ERROR).exists() or (d / "est.json").exists():
                continue
            if not photos_of(d):
                out["without_photos"].append(rel(d, root))
                continue
            os.replace(d / ERROR, d / f"{ERROR}.retried-{int(now)}")
            if (d / ACCEPTED).exists():
                os.replace(d / ACCEPTED, d / f"{ACCEPTED}.retried-{int(now)}")
            out["retried"].append(rel(d, root))
    return out


def photo_folders(run: Path) -> list[Path]:
    """Every folder of the run with photos: its poses (sessions/*/configs/*) and the earlier looks of
    poses taken again (sessions/*/retakes/*)."""
    return sorted(p for p in [*Path(run).glob("sessions/*/configs/*"), *Path(run).glob("sessions/*/retakes/*")]
                  if photos_of(p))


def archived(worker: str, run_name: str, holding: dict | None = None, root: Path | None = None,
             now: float | None = None) -> dict:
    """`worker` has the whole run (`jobs`'s `archive`): `holding` {folder relative to the run: the
    inputs digest of the photos it holds there}, as it read them after pulling the run whole. Recorded
    (each worker's own), then the photos of exactly those folders, as they are here, deleted
    (cleanup_run). Refused while the run goes on or has poses to solve."""
    root = root or home()
    run = resolve_run(run_name, root)
    if not settled(run):
        raise RemoteError(f"{run_name} is not settled (it runs, or has poses to solve)")
    doc = read_json(run / RUN_STATE) or {}
    doc.setdefault("archived", {"worker": worker, "t": now or time.time()})
    doc.setdefault("holding", {})[_safe(worker)] = {str(k): str(v) for k, v in (holding or {}).items()}
    write_json(run / RUN_STATE, doc)
    return {"run": run_name, "cleanup": cleanup_run(run, root)}


def cleanup_run(run: Path, root: Path | None = None) -> dict:
    """Delete the photos of an archived run's folders (photo_folders) that a worker holds exactly as
    they are here (the digest it reported in `archived` = theirs now); the small files stay, and a
    folder no worker holds keeps its photos (said in `kept`). Recorded in the run's remote_run.json."""
    run = Path(run)
    doc = read_json(run / RUN_STATE) or {}
    if not doc.get("archived"):
        return {"deleted": 0, "freed_mb": 0.0, "kept": [], "why": "not archived by a worker yet"}
    held: dict[str, set] = {}
    for per in (doc.get("holding") or {}).values():
        for k, v in per.items():
            held.setdefault(k, set()).add(v)
    deleted, freed, kept = 0, 0, []
    for pose in photo_folders(run):
        name = pose.relative_to(run).as_posix()
        inputs = pose_inputs(pose)
        if inputs is None or inputs["digest"] not in held.get(name, ()):
            kept.append(name)
            continue
        for p in photos_of(pose):
            try:
                freed += p.stat().st_size
                p.unlink()
                deleted += 1
            except FileNotFoundError:             # another cleanup got there first
                pass
    if deleted or "photos_deleted" not in doc:
        doc["photos_deleted"] = {"t": time.time(), "deleted": deleted + int((doc.get("photos_deleted") or {}).get("deleted", 0)),
                                 "kept": kept}
        write_json(run / RUN_STATE, doc)
    return {"deleted": deleted, "freed_mb": round(freed / 1e6, 1), "kept": kept}


def cleanup(root: Path | None = None) -> dict:
    """cleanup_run for every archived remote run that still has photos; {run: what was done}."""
    root = root or home()
    out = {}
    for run in remote_runs(root):
        if (read_json(run / RUN_STATE) or {}).get("archived") and any(run.glob("sessions/*/*/*/*" + PHOTO_SUFFIX)):
            out[rel(run, root)] = cleanup_run(run, root)
    return out


# ---- what the console shows ----------------------------------------------------------------------

def run_status(run: Path, root: Path | None = None, now: float | None = None) -> dict | None:
    """A remote run's solving, for the console: poses queued (taken, not solved), how many wait for
    the mount, the workers connected (`lanes`: their solve processes), and one line to show. None
    for a run solved on this computer."""
    run = Path(run)
    if not is_remote(run):
        return None
    todo = open_poses(run)
    queued, waiting = len(todo), sum(mount_pending(s) for s, _ in todo)
    ws = [w for w in workers(root, now) if w["connected"]]
    name = rel(run, root)
    ok = [w for w in ws if not {name, ALL} & set(w.get("refuse") or [])]
    lanes = sum(max(int(w.get("lanes") or 1), 1) for w in ok)
    if not queued:
        text = "every pose taken is solved"
    elif not ws:
        text = (f"waiting for a Mac to solve: {queued} pose{'s' * (queued != 1)} queued "
                "(start the worker on the Mac: orca-rig-worker --pi orca-pi.local)")
    elif not ok:
        w = ws[0]
        text = (f"{w['name']} is connected but not solving: {w.get('problem') or 'another checkout'}; "
                f"{queued} pose{'s' * (queued != 1)} queued")
    else:
        text = f"solving on {', '.join(w['name'] for w in ok)}: {queued} pose{'s' * (queued != 1)} queued"
    if queued and waiting:
        text += f" ({waiting} wait for the baseline's solve)"
    return {"mode": REMOTE, "queued": queued, "waiting_mount": waiting, "connected": bool(ok), "lanes": lanes,
            "workers": [{k: w.get(k) for k in ("name", "host", "lanes", "seen_s", "problem")} for w in ws],
            "text": text}


def solver_problem(root: Path | None = None, now: float | None = None, code: str | None = None,
                   description: str | None = None) -> str | None:
    """Why a run started now would have no Mac solving it (None: one is connected, solves, and has
    the deployed rig code `code` and the hand model's `description`, or was told to take any)."""
    ws = [w for w in workers(root, now) if w["connected"]]
    if not ws:
        return ("no Mac is connected to solve its photos: start the worker on the Mac "
                "(orca-rig-worker --pi orca-pi.local) and wait until it says connected")
    why = []
    for w in ws:
        if ALL in (w.get("refuse") or []):
            why.append(f"{w['name']} is connected but not solving: {w.get('problem') or 'it says it cannot'}")
        elif code and not w.get("any_code") and not same_commit(w.get("code"), code):
            why.append(f"{w['name']} has rig code {str(w.get('code'))[:12]}, this computer {code[:12]}")
        elif description and not w.get("any_description") and not same_commit(w.get("description"), description):
            why.append(f"{w['name']} has orcahand_description {str(w.get('description'))[:12]}, this computer "
                       f"{description[:12]}")
        else:
            return None
    return "; ".join(why)


def start_problem(need_mac: bool = True) -> str | None:
    """Why a hand run may not start on this computer now (None: it may): too little disk for its
    photos and, for a run a Mac solves (STUDY_SOLVE=remote), a code or hand model version this
    computer cannot say (no Mac would take the run), or (`need_mac`: a measurement) no Mac connected
    that solves with them: the assembler starts the worker before the run, and its Mac may sleep
    afterwards. The one button's camera check may queue for a Mac (its wait ends in the operator's
    Continue, night.operator_continue)."""
    if why := free_space_problem():
        return why
    if not enabled():
        return None
    try:
        from visual_calibration.hand_model import provenance
        description = provenance().get("orcahand_description")
    except Exception:
        description = None
    if not code_version():
        return "this computer's rig code version is unknown (no ~/rig/DEPLOYED): deploy it with deploy.sh"
    if not description:
        return "this computer's hand model (orcahand_description) commit is unknown"
    return solver_problem(code=code_version(), description=description) if need_mac else None


def free_gb(path: Path | None = None) -> float:
    p = Path(path or home())
    while not p.exists() and p != p.parent:
        p = p.parent
    return shutil.disk_usage(p).free / 1e9


def min_free_gb() -> float:
    try:
        return float(os.environ.get(MIN_FREE_ENV) or MIN_FREE_GB)
    except ValueError:
        return MIN_FREE_GB


def free_space_problem(path: Path | None = None, need_gb: float | None = None) -> str | None:
    """Why no run may start for lack of disk (None: enough): below `need_gb` free (ORCA_MIN_FREE_GB,
    else MIN_FREE_GB) even after the archived runs' photos are cleaned up."""
    need = min_free_gb() if need_gb is None else need_gb
    if free_gb(path) >= need:
        return None
    try:
        with calls_lock():
            cleanup()
    except Exception:
        pass
    have = free_gb(path)
    if have >= need:
        return None
    waiting = len([r for r in remote_runs() if not (read_json(r / RUN_STATE) or {}).get("archived")])
    whose = f"{waiting} run's" if waiting == 1 else f"{waiting} runs'"
    return (f"only {have:.1f} GB free on this computer, a run needs {need:g} GB"
            + (f": {whose} photos wait for a Mac to take them (start orca-rig-worker on the Mac)" if waiting else ""))


# ---- command line (run on the Pi by the worker, over SSH) ----------------------------------------

def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="rig-remote", description=__doc__.split("\n\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    j = sub.add_parser("jobs")
    j.add_argument("--worker", required=True)
    j.add_argument("--want", type=int, default=WANT)
    j.add_argument("--lanes", type=int)
    j.add_argument("--host")
    j.add_argument("--code")
    j.add_argument("--description")
    j.add_argument("--problem")
    j.add_argument("--refuse", action="append", default=[],
                   help=f"a run (relative to ORCA_HOME) it cannot solve; {ALL}: none")
    j.add_argument("--any-code", action="store_true")
    j.add_argument("--any-description", action="store_true")
    a = sub.add_parser("accept")
    a.add_argument("--worker", required=True)
    r = sub.add_parser("archived")
    r.add_argument("--worker", required=True)
    r.add_argument("--run", required=True)
    t = sub.add_parser("retry", help="a run's failed poses solved again (rig-remote status lists the runs)")
    t.add_argument("--run", required=True)
    sub.add_parser("cleanup")
    s = sub.add_parser("status")
    s.add_argument("--run")
    sub.add_parser("free")
    args = p.parse_args(argv)
    locked = (calls_lock() if args.cmd in ("jobs", "accept", "archived", "retry", "cleanup")
              else contextlib.nullcontext())
    try:
        with locked:
            out = _call(args)
    except RemoteError as e:
        print(json.dumps({"error": str(e)}))
        return 2
    print(json.dumps(out, indent=1))
    return 0


def _call(args) -> dict:
    if args.cmd == "jobs":
        out = jobs(args.worker, args.want, {"lanes": args.lanes, "host": args.host, "code": args.code,
                                            "description": args.description, "problem": args.problem,
                                            "refuse": args.refuse or None, "any_code": args.any_code or None,
                                            "any_description": args.any_description or None})
    elif args.cmd == "accept":
        doc = json.loads(sys.stdin.read() or "{}")
        out = {"results": accept(args.worker, doc.get("results") or [], solver=doc.get("solver"))}
    elif args.cmd == "retry":
        out = retry(args.run)
    elif args.cmd == "archived":
        out = archived(args.worker, args.run, (json.loads(sys.stdin.read() or "{}")).get("holding") or {})
    elif args.cmd == "cleanup":
        out = cleanup()
    elif args.cmd == "status":
        runs = [resolve_run(args.run)] if args.run else remote_runs()
        out = {"workers": workers(), "runs": {rel(r): run_status(r) for r in runs},
               "free_gb": round(free_gb(), 1)}
    else:
        out = {"free_gb": round(free_gb(), 1), "problem": free_space_problem()}
    return out


if __name__ == "__main__":
    sys.exit(main())
