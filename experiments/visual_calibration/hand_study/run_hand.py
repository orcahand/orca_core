"""Measure one hand on the camera rig, end to end: a new run folder under the rig
(``<ORCA_HOME>/rigs/<rig id>/runs/<hand id>/<YYYYMMDD-HHMMSS>/``, hand_study.paths), the hand's
config in force written there (orca_core's standalone copy of its model with the hand's measured
ranges: the plans span it; the packaged config is never edited), the quick run (night_quick)
built and run with its solve workers, and the fitted hard stops staged in the run (its
proposed/joint_ranges.yaml), made the hand's joint_ranges.yaml in its folder (in force at its next
connect) only when the run succeeded.

    python -m hand_study.run_hand [--hand-id ID] [--tag TAG] [--workers 3] [--limit N] [--dry]
    python -m hand_study.run_hand --resume RUN_FOLDER [--workers 3]     # go on where it stopped
    python -m hand_study.run_hand --check [RUN_FOLDER]                  # the ~5 min camera check after it

A measurement succeeded (`outcome`) when its night finished every step (not stopped, no error, not
cut by its deadline) and exited 0, and its fit recorded at least one joint's range; `finish` says so
once, at the run's end, in its run.yaml (`successful`, `why`), and only then are its ranges made the
hand's. It exits 0 only then. Only such a run's ranges may go onto the hand's board (`ranges_run`).
The check (night_check, a run folder of its own naming the measurement it checks) photographs a few
poses with the ranges in force once the hand reconnected, and fails only when too few of them are
solved well.

The hand is the one connected to orca-ui (/api/hand/info), or --hand-id, a hand with a folder in
orca_core's hand store on this computer (preflight then checks it is the one connected). The
plans are built in a child process: they read the run's config when imported (STUDY_ROM_CONFIG).
A run that stopped resumes with --resume (the command it prints). orca-ui starts this as a child
process of its own and shows a run from its files (progress, results); such a run ends its whole process group
when the console is gone (watch_console), and says at once when a solve worker dies.
"""

from __future__ import annotations

import argparse
import json
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

from orca_core import hand_store, write_standalone_config
from orca_core.utils.utils import read_yaml, write_yaml_atomic

from hand_study import paths, protocols
from visual_calibration.rig_config import RigConfig

HERE = Path(__file__).parents[1]
MEASURE = "night_quick"     # run.yaml protocol of a measurement
CHECK = "night_check"       # of the camera check after one


def the_hand(hand_id: str | None) -> tuple[str, str, dict[str, list[float]]]:
    """(id, model, joint ranges in force) of the hand: the one orca-ui has, or `hand_id`'s folder."""
    if hand_id is None:
        from hand_study.hw import call
        info = call("/hand/info")
        hand_id = (info.get("hand") or {}).get("id")
        if not hand_id:
            raise SystemExit("orca-ui has no hand: connect it, or name it with --hand-id")
        return hand_id, info["model_name"], {j["id"]: list(j["rom"]) for j in info["joints"]}
    from hand_study.mapping import orca_core_config, stored_ranges
    folder = hand_store.hand_dir(hand_id)
    model = (read_yaml(folder / hand_store.HAND_FILE) or {}).get("model")
    if not model:
        raise SystemExit(f"no hand {hand_id} with a model on this computer ({folder}): connect it once first")
    config = orca_core_config(model, stored_ranges(folder, model))
    return hand_id, model, {j: list(r) for j, r in config.joint_roms_dict.items()}


def run_config(run: Path, model: str, roms: dict[str, list[float]]) -> Path:
    """The model's complete config in the run, with the hand's ranges in force."""
    path = Path(write_standalone_config(str(run / "bench" / model / "config.yaml"), model_name=model))
    doc = read_yaml(path)
    doc["joint_roms"] = {**doc["joint_roms"], **roms}
    write_yaml_atomic(path, doc)
    return path


REFERENCE_FILE = "reference.yaml"


def reference_config(run: Path, model: str) -> Path:
    """The model's complete config in the run with the model's own ranges: the frame every run plans
    its poses in, whatever ranges are in force (protocols: planned on a fixed reference)."""
    return Path(write_standalone_config(str(run / "bench" / model / REFERENCE_FILE), model_name=model))


def run_env(run: Path, cfg: Path) -> dict:
    """The environment of every process of the run: its folder, its config, this ORCA_HOME (absolute,
    so a child started elsewhere agrees on it) and this experiment on the path."""
    return {**os.environ, paths.RUN_ENV: str(run), "STUDY_ROM_CONFIG": str(cfg),
            hand_store.ORCA_HOME_ENV: str(hand_store.orca_home()),
            "PYTHONPATH": os.pathsep.join(filter(None, [str(HERE), os.environ.get("PYTHONPATH")]))}


def the_rig(rig_id: str | None = None) -> RigConfig:
    """The rig: `rig_id`, else the one orca-ui has connected (paths.RIG_ENV, set when it starts the
    run), else the one turntable.yaml pins."""
    return RigConfig.load(rig_id=rig_id or os.environ.get(paths.RIG_ENV) or None)


def watch_console() -> None:
    """A run orca-ui started (paths.CONSOLE_ENV: its pid, this process's parent) ends its whole
    process group when the console is gone (quit, crashed, killed): nothing drives the hand without it."""
    pid = os.environ.get(paths.CONSOLE_ENV)
    if not pid:
        return

    def watch():
        while os.getppid() == int(pid):
            time.sleep(1.0)
        print("orca-ui is gone: the run ends", flush=True)
        os.killpg(os.getpgrp(), signal.SIGKILL)
    threading.Thread(target=watch, daemon=True, name="console-watch").start()


def check_segmenter(env: dict) -> None:
    """The solve workers' segmenter loads (BiRefNet: torch, transformers, its weights) before anything moves."""
    done = subprocess.run([sys.executable, "-c", "from hand_study import segment; segment.masker()"], cwd=HERE,
                          env=env, capture_output=True, text=True)
    if done.returncode:
        why = (done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1]
        raise SystemExit(f"the solve workers' segmenter {env.get('STUDY_SEGMENTER')} does not load: {why}")


def watch_workers(procs: list[subprocess.Popen], logs: list[Path], path: Path) -> None:
    """Each solve worker's pid, log and whether it is alive, in `path` (read by run_hand.progress),
    a worker's death said at once."""
    def state():
        return [{"pid": p.pid, "log": str(log), "alive": p.poll() is None, "returncode": p.returncode}
                for p, log in zip(procs, logs)]

    def watch():
        last = None
        while True:
            now = state()
            if now != last:
                paths.write_json(path, now)
                for w in now:
                    if not w["alive"] and w["returncode"] not in (None, -signal.SIGTERM):
                        print(f"solve worker {w['pid']} died (exit {w['returncode']}): see {w['log']}", flush=True)
                last = now
            if not any(w["alive"] for w in now):
                return
            time.sleep(2.0)
    paths.write_json(path, state())
    threading.Thread(target=watch, daemon=True, name="worker-watch").start()


def main(hand_id: str | None, tag: str | None, workers: int, segmenter: str, motors: str, hours: float,
         limit: int | None, dry: bool, check: Path | bool | None = None,
         protocol: str = protocols.DEFAULT) -> tuple[Path, bool]:
    """A new run of the hand: a measurement with `protocol` (protocols.DESIGNS: the console's
    "short", or "full"), or with `check` the camera check of the measurement run `check` (True: the
    hand's newest successful one on this rig)."""
    protocols.design(protocol)
    hand, model, roms = the_hand(hand_id)
    of = None
    if check:
        of = Path(check).expanduser().absolute() if check is not True else latest_successful(hand)
        if of is None:
            raise SystemExit(f"no successful measurement of {hand} on this rig to check: measure it first")
        if paths.run_info(of).get("hand") != hand or is_check(of):
            raise SystemExit(f"{of} is not a measurement of {hand}")
        o = outcome(of)
        if not o["successful"]:
            raise SystemExit(f"{of} is not a successful measurement of {hand} ({o['why']}): check a successful one")
    run = paths.new_run(the_rig(), hand, protocol=CHECK if of else MEASURE, model=model,
                        **({"check_of": str(of)} if of else {"design": protocol}))
    tag = tag or f"{hand}-{run.name}"
    write_yaml_atomic(run / paths.RUN_FILE, {**paths.run_info(run), "tag": tag})
    cfg = run_config(run, model, roms)
    ref = reference_config(run, model)
    env = run_env(run, cfg)
    plan = (["hand_study.night_check", tag, "--run", "c" + run.name, "--of", str(of)] if of
            else ["hand_study.night_quick", tag, "--run", "q" + run.name, "--protocol", protocol])
    subprocess.run([sys.executable, "-m", *plan, "--bench", str(cfg.parent), "--hand", hand, "--motors", motors,
                    "--in-force", str(cfg)],
                   cwd=HERE, env={**env, "STUDY_ROM_CONFIG": str(ref)}, check=True)   # planned over the model's ranges
    spec_path = run / "night" / f"{tag}.json"
    spec = json.loads(spec_path.read_text())
    if limit:                                   # a dry run: a few poses per block
        for s in spec["steps"]:
            if s["kind"] == "collect" and s["name"] != "N00-baseline":
                s["limit"] = limit
        spec_path.write_text(json.dumps(spec, indent=1))
    print(f"run {run}\ntag {tag}", flush=True)
    if dry:
        subprocess.run([sys.executable, "-m", "hand_study.night", tag, "--dry"], cwd=HERE, env=env, check=True)
        return run, True
    return go(run, workers, segmenter, hours)


def go(run: Path, workers: int, segmenter: str, hours: float) -> tuple[Path, bool]:
    """Run (or resume) the run's night with its solve workers; then say what came of it (`finish`).
    True when the run succeeded: a measurement's `outcome`, a check's `check_outcome`."""
    info = {**{k: v for k, v in paths.run_info(run).items() if k not in END_KEYS}, RUNNER_KEY: os.getpid()}
    write_yaml_atomic(run / paths.RUN_FILE, info)     # a resumed run has not ended yet; this process runs it
    tag = info["tag"]
    env = {**run_env(run, run / "bench" / info["model"] / "config.yaml"), "STUDY_SEGMENTER": segmenter}
    spec = json.loads((run / "night" / f"{tag}.json").read_text())
    logs = [run / "night" / f"{tag}-worker{i}.log" for i in range(workers)]
    procs: list[subprocess.Popen] = []
    try:
        if workers:
            check_segmenter(env)
        procs = [subprocess.Popen([sys.executable, "-m", "hand_study.worker", *spec["sessions"], "--follow"],
                                  cwd=HERE, env=env, stderr=subprocess.STDOUT, stdout=log.open("a")) for log in logs]
        watch_workers(procs, logs, run / "night" / "workers.json")
        time.sleep(3.0 if procs else 0.0)
        dead = [str(log) for p, log in zip(procs, logs) if p.poll() is not None]
        if dead:
            raise SystemExit(f"a solve worker died at its start: see {', '.join(dead)}")
        night = subprocess.run([sys.executable, "-m", "hand_study.night", tag, "--hours", str(hours)], cwd=HERE, env=env)
    except BaseException as e:
        record_end(run, f"the run ended early: {e or type(e).__name__}")
        raise
    finally:
        for p in procs:
            p.send_signal(signal.SIGTERM)
    state = read_json(run / "night" / f"{tag}.state.json")
    print(f"night {state.get('state')}" + (f": {state.get('error')}" if state.get("error") else ""))
    if is_check(run):
        res = check_results(run) or {}
        a, m = (res.get("accuracy") or {}).get("all") or {}, (res.get("measured_after") or {}).get("all") or {}
        if res:
            print(f"check: {res['n']} of {res['poses']} poses solved well; rms {a.get('rms')} deg, max {a.get('max')} "
                  f"deg; the measurement's held-out: rms {m.get('rms')}, max {m.get('max')}")
    else:
        out = read_json(run / "proposed" / "hardstops.json")
        if out.get("joint_ranges"):
            from hand_study.hardstops import ranges_summary
            print(ranges_summary(out["joint_ranges"]))
        else:
            print("joint ranges: none recorded")
    o = finish(run, night.returncode)
    complete = o["successful"]
    if complete and not is_check(run) and o["recorded"]:
        print(f"joint ranges now the hand's: {o['in_force']}")
    if not is_check(run) and o["missing"]:
        print(f"NOT MEASURED (they keep the range in force before): {', '.join(o['missing'])}")
    print("successful" if complete else f"NOT successful: {o['why']}"
          + ("" if is_check(run) else "; the hand's joint ranges are unchanged"))
    if not complete:
        print(f"resume: cd {HERE} && {hand_store.ORCA_HOME_ENV}={env[hand_store.ORCA_HOME_ENV]} "
              f"PYTHONPATH={env['PYTHONPATH']} {sys.executable} -m hand_study.run_hand --resume {run} "
              f"--workers {workers} --segmenter {segmenter}")
    return run, complete


read_json = paths.read_json
END_KEYS = ("successful", "why", "ended")      # run.yaml: how the run ended (`finish`)
RUNNER_KEY = "runner_pid"                       # run.yaml: the run_hand process running it (`go`)


def record_end(run: Path, why: str | None) -> None:
    """The run's end in its run.yaml: successful (`why` None) or not, and why."""
    write_yaml_atomic(run / paths.RUN_FILE, {**paths.run_info(run), "successful": why is None, "why": why,
                                             "ended": time.strftime("%Y-%m-%dT%H:%M:%S%z")})


def finish(run: Path, returncode: int | None) -> dict:
    """Say once, at the run's end, whether it succeeded: its files say so (a measurement's night
    finished every step and its fit recorded a joint; a check solved enough poses) and its night
    exited 0 (`returncode`). run.yaml records the verdict first (`record_end`, which `outcome` and
    `check_outcome` require); then a measurement that succeeded has its staged ranges made the hand's
    joint_ranges.yaml (hardstops.promote_ranges), and when that fails its verdict is rewritten as not
    successful, saying why: the hand's file never holds a run's ranges without a verdict saying so.
    Returns that outcome."""
    check = is_check(run)
    why = (_check_files if check else _measurement_files)(run)["why"]
    if why is None and returncode != 0:
        why = f"the night exited with {returncode}"
    record_end(run, why)
    if why is None and not check:
        from hand_study import hardstops
        try:
            hardstops.promote_ranges(run, paths.run_info(run)["hand"])
        except Exception as e:                  # the run's ranges are not the hand's: not successful
            record_end(run, f"its ranges could not be made the hand's ({type(e).__name__}: {e})")
    return check_outcome(run) if check else outcome(run)


# What a console shows of a run (orca-ui's "Measure joint ranges"): read from its files, never from the process.

STEP_LABELS = {"preflight": "preflight", "snapshot": "calibration snapshot", "N00-baseline": "baseline pose",
               "mount": "mount fit", "N07-short": "training poses", "N08-V": "held-out poses",
               "ranges": "joint ranges fit", "accuracy": "held-out accuracy", "C01-check": "check poses",
               "check": "check accuracy"}


def runs_dir(hand_id: str, rig_id: str | None = None) -> Path:
    """Where the rig keeps `hand_id`'s runs (paths.new_run)."""
    return Path(the_rig(rig_id).own_file("runs")) / hand_store.hand_dir(hand_id).name


def is_check(run: Path) -> bool:
    """Whether a run folder is a camera check (night_check), not a measurement."""
    return paths.run_info(run).get("protocol") == CHECK


def hand_runs(hand_id: str, rig_id: str | None = None) -> list[Path]:
    """The hand's run folders on this rig, newest first (measurements and checks)."""
    root = runs_dir(hand_id, rig_id)
    return sorted((d for d in root.iterdir() if (d / paths.RUN_FILE).exists()), reverse=True) if root.is_dir() else []


def latest_run(hand_id: str, with_results: bool = False, rig_id: str | None = None,
               check: bool = False) -> Path | None:
    """The hand's newest measurement on this rig (with_results: the newest with a fit), or with
    `check` its newest camera check (with_results: one that computed its accuracy), or None."""
    result = "check.json" if check else "hardstops.json"
    return next((d for d in hand_runs(hand_id, rig_id) if is_check(d) == check
                 and (not with_results or (d / "proposed" / result).exists())), None)


def latest_successful(hand_id: str, rig_id: str | None = None) -> Path | None:
    """The hand's newest successful measurement on this rig (`outcome`), or None."""
    return next((d for d in hand_runs(hand_id, rig_id) if not is_check(d) and outcome(d)["successful"]), None)


def night_files(run: Path) -> tuple[dict, dict]:
    """The run's night spec and state ({} before night_quick wrote them): its tag's (run.yaml), else
    the first spec in night/."""
    tag = paths.run_info(run).get("tag")
    specs = [run / "night" / f"{tag}.json"] if tag and (run / "night" / f"{tag}.json").exists() else \
        [p for p in sorted((run / "night").glob("*.json")) if not p.name.endswith(".state.json")
         and p.name != "workers.json"]
    if not specs:
        return {}, {}
    return read_json(specs[0]), read_json(specs[0].with_name(specs[0].stem + ".state.json"))


def _finished(state: dict) -> str | None:
    """Why the night did not finish every step, or None when it did."""
    if state.get("state") == "aborted":
        return f"the run failed: {state.get('error') or 'aborted'}"
    if state.get("state") != "done":
        return "the run did not finish: it was stopped, or is still running"
    if state.get("cut_short"):
        return f"the run reached its deadline before {state['cut_short']}"
    return None


def _alive(pid) -> bool:
    try:
        os.kill(int(pid), 0)
    except PermissionError:                     # alive, someone else's
        return True
    except (OSError, ValueError, TypeError):
        return False
    return True


def _ended(run: Path) -> str | None:
    """Why the run's own end (`finish`, in its run.yaml) does not say it succeeded, None when it does.
    Without a verdict: still running while the run_hand process that runs it (`go`) is alive; killed
    before its verdict when that process is gone; a run without one was measured before runs
    recorded their verdicts (their files are never taken for one: measure again)."""
    info = paths.run_info(run)
    if "successful" in info:
        return None if info["successful"] else (info.get("why") or "the run did not succeed")
    again = "check again" if info.get("protocol") == CHECK else "measure again"
    pid = info.get(RUNNER_KEY)
    if pid is None:
        return f"{'checked' if info.get('protocol') == CHECK else 'measured'} before verdicts were recorded: {again}"
    if _alive(pid):
        return "the run has not ended: it is still running"
    return f"the run was stopped or killed before it recorded its verdict: {again}"


def _measurement_files(run: Path) -> dict:
    """`outcome` from the run's files alone (what `finish` decides on)."""
    _, state = night_files(run)
    fit = read_json(run / "proposed" / "hardstops.json")
    rec = fit.get("joint_ranges") or {}
    recorded = sorted(rec.get("recorded") or [])
    missing = sorted(j for j in fit.get("stops") or {} if j not in recorded)
    why = _finished(state) or (None if rec.get("path") else
                               "no joint passed the fit's coverage check: no range was recorded")
    return {"successful": why is None, "why": why, "recorded": recorded, "missing": missing}


def outcome(run: Path) -> dict:
    """Whether a measurement succeeded (for now; TODO(quality gate)): its night finished every step
    (not stopped, no error, not cut by its deadline) and its fit recorded at least one joint's range
    (hardstops.record_ranges: the coverage check, MIN_SPAN), and its end (`finish`, run.yaml) says so:
    its night exited 0 and its ranges were made the hand's. `recorded` the joints the run staged
    for the hand's joint_ranges.yaml, `missing` the fit's joints that were not (they keep the
    model's range), `in_force` the hand's joint_ranges.yaml once the run succeeded (else None),
    `why` it did not succeed."""
    o = _measurement_files(run)
    why = o["why"] or _ended(run)
    rec = read_json(run / "proposed" / "hardstops.json").get("joint_ranges") or {}
    return {**o, "successful": why is None, "why": why, "in_force": rec.get("path") if why is None else None}


def _check_files(run: Path) -> dict:
    """`check_outcome` from the run's files alone (what `finish` decides on)."""
    _, state = night_files(run)
    res = read_json(run / "proposed" / "check.json")
    why = check_failed(res) if res and not res.get("ok") else _finished(state)
    if why is None and not res:
        why = "the check ended without computing its accuracy"
    if why is None and res.get("differs"):
        why = (f"the ranges in force are not the ones {Path(str(res.get('of'))).name} measured for "
               f"{', '.join(res['differs'])}: reconnect the hand (they take effect at connect), then check again")
    return {"successful": why is None, "why": why}


def check_failed(res: dict) -> str:
    """Why a camera check (quick.in_force, night.check) failed: the joints over their limit (each with
    its RMS and limit, checked twice when it was), or too few poses solved well, the poses not solved
    well named with how often each was taken."""
    unsolved, attempts = res.get("unsolved") or [], res.get("attempts") or {}
    named = [f"{p} ({attempts[p]} attempt{'s' if attempts[p] > 1 else ''})" if p in attempts else p for p in unsolved]
    parts = []
    if res.get("failed"):
        joints = res.get("joints") or {}

        def one(j):
            d = joints.get(j) or {}
            first = d.get("first")
            return (f"{j} {d.get('rms')}° over its limit {d.get('limit')}°"
                    + (f" (first {first.get('rms')}°)" if first else ""))
        parts.append(f"{len(res['failed'])} joint{'s' if len(res['failed']) > 1 else ''} over the measurement's "
                     f"RMS on the same poses plus its margin: {', '.join(one(j) for j in res['failed'])}")
    if res["n"] < res["min_solved"]:
        parts.append(f"the check solved {res['n']} of its {res['poses']} poses well (needs {res['min_solved']})"
                     + (f"; not solved well: {', '.join(named)}" if named else ""))
    return "; ".join(parts) or "the check failed"


def check_outcome(run: Path) -> dict:
    """Whether a camera check succeeded: its night finished, enough of its poses were solved well
    (night_check.CHECK_MIN_SOLVED), no joint was over its limit (scoring.check_joints, checked twice),
    the ranges in force were the measurement's (no `differs`), and its end (`finish`, run.yaml) says
    so; `why` it did not."""
    why = _check_files(run)["why"] or _ended(run)
    return {"successful": why is None, "why": why}


def check_results(run: Path) -> dict | None:
    """A camera check's numbers (quick.in_force: per joint and overall RMS / max with the ranges in
    force, beside the measurement's own check after), with the run it checked; None before its
    check step ran."""
    res = read_json(run / "proposed" / "check.json")
    if not res:
        return None
    info = paths.run_info(run)
    return {**res, "check": str(run), "of": info.get("check_of") or res.get("of"), "started": info.get("started")}


SOURCE = re.compile(r"camera rig (?P<rig>[^,\s]+), run (?P<run>[^,\s]+)")   # hardstops.measured_by


def ranges_run(hand_id: str, doc: dict | None) -> tuple[Path | None, str | None]:
    """The successful measurement of `hand_id` that `doc` (its joint_ranges.yaml) holds the ranges
    of, or None and why not: only such ranges may go onto the hand's board. The file names the rig
    and the run that measured it (its source); that run must be this hand's, successful, and have
    recorded exactly these ranges."""
    roms = (doc or {}).get("joint_roms") or {}
    if not roms:
        return None, "this computer holds no measured joint ranges for the hand: measure it first"
    source = str(doc.get("source") or "")
    m = SOURCE.match(source)
    if not m:
        return None, f"the hand's joint ranges were not measured by a run on a camera rig (source: {source or 'none'})"
    try:
        run = runs_dir(hand_id, m["rig"]) / m["run"]
    except Exception as e:                      # a rig this computer cannot load
        return None, f"the run that measured the hand's ranges ({m['run']} on rig {m['rig']}) is not here: {e}"
    if not (run / paths.RUN_FILE).exists() or paths.run_info(run).get("hand") != hand_id:
        return None, f"the run that measured the hand's ranges ({m['run']} on rig {m['rig']}) is not on this computer"
    o = outcome(run)
    if not o["successful"]:
        return None, f"the run that measured the hand's ranges, {run.name}, did not succeed: {o['why']}"
    stops = read_json(run / "proposed" / "hardstops.json").get("stops") or {}
    if set(roms) != set(o["recorded"]) or any(
            not all(abs(float(a) - float(b)) <= 1e-6 for a, b in zip(roms[j], stops[j]["new"])) for j in roms):
        return None, f"the hand's joint_ranges.yaml no longer holds what run {run.name} measured"
    return run, None


def progress(run: Path) -> dict:
    """Each step (done, running or to do; a block's poses), the time left (from the spec's minutes, a
    block's scaled by the poses still to take; the block being taken at its own pace once it has
    taken RATE_AFTER poses), and the newest photo of each camera (paths in the run)."""
    spec, state = night_files(run)
    current = state.get("step") if state.get("state") == "running" else None
    steps, left_s = [], 0.0
    for st in spec.get("steps", []):
        done = st["name"] in state.get("done", {})
        item = {"name": st["name"], "label": STEP_LABELS.get(st["name"], st["name"]),
                "state": "done" if done else "running" if st["name"] == current else "todo"}
        seconds = 60.0 * float(st.get("minutes") or 0)
        if st.get("session"):
            total = min(int(st["poses"]), int(st.get("limit") or st["poses"]))
            metas = list(Path(st["session"]).glob("configs/*/meta.json"))
            taken = len(metas)
            item.update(poses=total, taken=min(taken, total))
            rate = pace(metas) if item["state"] == "running" else None
            seconds = (rate * max(total - taken, 0)) if rate else seconds * max(total - taken, 0) / max(total, 1)
        if item["state"] == "running" and not st.get("session"):
            seconds = max(seconds - (time.time() - float(state.get("step_t0") or time.time())), 0.0)
        if not done:
            left_s += seconds
        steps.append(item)
    return {"run": str(run), "tag": spec.get("tag"), "state": state.get("state") or ("planned" if spec else "starting"),
            "error": state.get("error"), "cut_short": state.get("cut_short"), "step": current, "steps": steps,
            "check": is_check(run),
            "recorded": bool((read_json(run / "proposed" / "hardstops.json").get("joint_ranges") or {}).get("path")),
            "workers": read_json(run / "night" / "workers.json") or [],
            "eta_s": round(left_s) if spec and state.get("state") not in ("done", "aborted") else None,
            "photos": last_photos(run, spec), "drift": drift(run, spec)}


RATE_AFTER = 5             # poses a block takes before its own pace sets its time left
PACE_LAST = 10             # the gaps between its last poses' starts the pace is the median of


def pace(metas: list[Path]) -> float | None:
    """A block's seconds per pose, once it has RATE_AFTER poses: the median gap between consecutive
    starts (meta.json t0) of its last PACE_LAST + 1 poses, so a cooling pause or a retake does not
    stretch the time left of every pose after it."""
    if len(metas) < RATE_AFTER:
        return None
    t = sorted(float(m["t0"]) for m in (read_json(p) for p in metas) if m.get("t0"))
    if len(t) < RATE_AFTER:
        return None
    last = t[-(PACE_LAST + 1):]
    rate = statistics.median(b - a for a, b in zip(last, last[1:]))
    return rate if rate > 0 else None


_SOLVED: dict[str, tuple[float, float | None]] = {}    # a solved pose's (t0, rms_px; None: suspect): read once


def drift(run: Path, spec: dict | None = None) -> dict | None:
    """How the run's fit residual (each solved pose's est.json rms_px, in the order the poses were
    taken) moves while it runs: `baseline_px` the median of its first DRIFT_POSES good poses
    (hardstops.good), `current_px` the median of the last DRIFT_POSES solved; suspect poses left
    out (`poses` counts the others). `fits`: every solved pose's rms_px in the order taken, None
    for a suspect one (the console's fit line). `warning` (rig_check.drift_warning) is None while
    the thresholds are off; it is never acted on: the run is not stopped or slowed. None before a
    pose is solved. A pose's est.json and meta.json are read once it is solved (the console polls
    this every few seconds)."""
    from hand_study.hardstops import RMS_MAX_PX
    from visual_calibration.rig_check import DRIFT_POSES, drift_warning
    spec = night_files(run)[0] if spec is None else spec
    poses = []
    for st in spec.get("steps", []):
        if not st.get("session"):
            continue
        for d in Path(st["session"]).glob("configs/*"):
            if str(d) not in _SOLVED:
                est = read_json(d / "est.json")
                if est.get("rms_px") is None:
                    continue                      # not solved yet (or est.json half written): next poll
                t0 = float(read_json(d / "meta.json").get("t0") or 0.0)
                _SOLVED[str(d)] = (t0, None if est.get("suspect") else float(est["rms_px"]))
            poses.append((*_SOLVED[str(d)], str(d)))
    if not poses:
        return None
    fits = [p[1] for p in sorted(poses, key=lambda p: (p[0], p[2]))]
    rms = [r for r in fits if r is not None]
    good = [r for r in rms if r <= RMS_MAX_PX][:DRIFT_POSES]
    baseline = round(statistics.median(good), 2) if len(good) == DRIFT_POSES else None
    current = round(statistics.median(rms[-DRIFT_POSES:]), 2) if len(rms) >= DRIFT_POSES else None
    return {"poses": len(rms), "window": DRIFT_POSES, "baseline_px": baseline, "current_px": current,
            "ratio": round(current / baseline, 2) if baseline and current else None,
            "warning": drift_warning(baseline, current), "fits": fits}


def last_photos(run: Path, spec: dict) -> dict[str, str]:
    """The newest photo of each camera (v<stop>.jpg is camera a, v<stop>_<c>.jpg camera c) in the
    latest block that has any, relative to the run."""
    for st in reversed([st for st in spec.get("steps", []) if st.get("session")]):
        found: dict[str, Path] = {}
        for f in Path(st["session"]).glob("configs/*/v*.jpg"):
            cam = f.stem.split("_", 1)[1] if "_" in f.stem else "a"
            if cam not in found or f.stat().st_mtime > found[cam].stat().st_mtime:
                found[cam] = f
        if found:
            return {c: str(f.relative_to(run)) for c, f in sorted(found.items())}
    return {}


def results(run: Path) -> dict | None:
    """Per joint the range in force before the run and the fitted one, whether it was measured (the
    fit's coverage check, hardstops.MIN_SPAN, and recorded: a fit that is not a range is left out,
    `rejected` says why; `uncalibrated`: the joint had no calibration to fit under), the joints the
    hand's joint_ranges.yaml no longer holds, and the accuracy on the validation block before and
    after (quick.check), and whether the run succeeded (`outcome`); None before the ranges step ran.
    `joint_ranges`: the hand's file the run's ranges were made (None unless it succeeded); `staged`:
    the run's own copy of them."""
    fit = read_json(run / "proposed" / "hardstops.json")
    if not fit:
        return None
    rec = fit.get("joint_ranges") or {}
    recorded = set(rec.get("recorded") or [])
    joints = {j: {"old": s["old"], "new": s["new"], "n": s["n"], "rms": s["rms"], "t_span": s["t_span"],
                  "measured": j in recorded if rec else bool(s["identifiable"]),
                  "rejected": (rec.get("rejected") or {}).get(j), "uncalibrated": bool(s.get("uncalibrated"))}
              for j, s in fit["stops"].items()}
    info = paths.run_info(run)
    o = outcome(run)
    return {"run": str(run), "hand": info.get("hand"), "rig": info.get("rig"), "started": info.get("started"),
            "poses": fit["n"], "min_span": fit.get("min_span"), "joint_ranges": o["in_force"],
            "staged": rec.get("staged"), "gone": rec.get("gone") or [], "joints": joints,
            "accuracy": read_json(run / "proposed" / "accuracy.json") or None, "outcome": o, "drift": drift(run)}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--hand-id", help="default: the hand connected to orca-ui")
    p.add_argument("--tag", help="default: <hand id>-<run folder>")
    p.add_argument("--workers", type=int, default=3, help="solve workers beside the runner (3: Diego, 28 Nov; 2 left the solves behind the photos)")
    p.add_argument("--segmenter", default="birefnet", help="STUDY_SEGMENTER of the workers (as the protocol's)")
    p.add_argument("--motors", default="dynamixel")
    p.add_argument("--hours", type=float, default=3.0)
    p.add_argument("--limit", type=int, help="dry run: poses per block")
    p.add_argument("--dry", action="store_true", help="build the run and list its steps; nothing moves")
    p.add_argument("--resume", type=Path, help="a run folder: go on where its night stopped")
    p.add_argument("--check", nargs="?", const=True, type=Path, metavar="RUN_FOLDER",
                   help="the ~8 min camera check of a measurement with the ranges in force (default: the "
                        "hand's newest successful one on this rig)")
    p.add_argument("--protocol", default=protocols.DEFAULT, choices=sorted(protocols.DESIGNS),
                   help="the measurement's training block: short (the console's: 3 points per joint + 6 random) "
                        "or full (4 points per joint + 6 random); both score the same held-out set")
    a = p.parse_args()
    watch_console()
    if a.resume:
        _, complete = go(a.resume.expanduser().absolute(), a.workers, a.segmenter, a.hours)
    else:
        _, complete = main(a.hand_id, a.tag, a.workers, a.segmenter, a.motors, a.hours, a.limit, a.dry, a.check,
                           a.protocol)
    sys.exit(0 if complete else 1)
