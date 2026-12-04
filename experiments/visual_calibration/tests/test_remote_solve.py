"""Remote solving (hand_study.remote on the Pi, hand_study.remote_worker on the Mac) on a local fake:
two folders (the Pi's ORCA_HOME and the Mac's mirror), a fake ssh that runs the command here, the
real rsync through it, and a fake solver in place of BiRefNet + the fit. Nothing touches hardware."""

from __future__ import annotations

import json
import os
import shutil
import stat
import sys
import time
from pathlib import Path

import pytest
import yaml

from hand_study import remote, remote_worker

HERE = Path(__file__).resolve().parents[1]
CORE = HERE.parents[1]
RIG = "RIG1"
CODE = "c0ffee1234567890c0ffee1234567890c0ffee12"

FAKE_SSH = """#!/bin/sh
# fake ssh: the options and the host dropped, the command run here
while [ $# -gt 0 ]; do
  case "$1" in -o|-i|-p|-l|-F) shift 2;; -*) shift;; *) break;; esac
done
shift
exec sh -c "$*"
"""

# The lanes' stand-in for hand_study.worker: est.json + views.npz for every pose with photos whose
# session's mount is known (a lock per pose, as the real one), then exits.
FAKE_SOLVER = r"""
import json, os, sys, hashlib
from pathlib import Path
for s in map(Path, sys.argv[1:]):
    if json.loads((s / "plan.json").read_text()).get("mount") == "pending":
        continue
    for d in sorted((s / "configs").glob("*")):
        if not (d / "meta.json").exists() or (d / "est.json").exists() or (d / "est.json.error").exists():
            continue
        try:
            os.close(os.open(d / "est.json.lock", os.O_CREAT | os.O_EXCL | os.O_WRONLY))
        except FileExistsError:
            continue
        photos = hashlib.sha256(b"".join(p.read_bytes() for p in sorted(d.glob("*.jpg")))).hexdigest()
        if (d / "meta.json").read_text().startswith('{"fail"') or os.path.exists(os.environ.get("FAKE_FAIL", "/-")):
            (d / "est.json.error").write_text("Traceback ...\nValueError: no hand in view")
        else:
            (d / "views.npz").write_bytes(b"views of " + photos.encode())
            (d / "est.json").write_text(json.dumps({"mount": [0.0] * 6, "rms_px": 3.0, "photos": photos,
                                                    "env": os.environ.get("STUDY_SEGMENTER"),
                                                    "run": os.environ["STUDY_RUN"]}))
        (d / "est.json.lock").unlink()
"""


@pytest.fixture(autouse=True)
def no_retry_wait(monkeypatch):
    """A failed pose is solved again at once here (the worker waits RETRY_WAIT_S on a Mac)."""
    monkeypatch.setattr(remote_worker, "RETRY_WAIT_S", (0.0, 0.0))


def photo(d: Path, name: str, data: bytes) -> None:
    (d / name).write_bytes(data)


def pose(session: Path, name: str, data: bytes = b"x", meta: str | None = None) -> Path:
    d = session / "configs" / name
    d.mkdir(parents=True, exist_ok=True)
    photo(d, "v045.jpg", b"A" * 2000 + data)
    photo(d, "v045_b.jpg", b"B" * 2000 + data)
    (d / "meta.json").write_text(meta or json.dumps({"q": {}, "before": {}}))
    return d


@pytest.fixture
def pi(tmp_path, monkeypatch):
    """The Pi's ORCA_HOME with one remote run: its baseline taken, the training block's 3 poses taken
    with its mount pending."""
    home = tmp_path / "pi"
    rig = home / "rigs" / RIG
    rig.mkdir(parents=True)
    (rig / "calibration.yaml").write_text("cameras: {}\n")
    (rig / "rig.yaml").write_text("id: rig-1\n")
    run = rig / "runs" / "ser-1" / "20261203-090000"
    (run / "bench" / "orcahand-right").mkdir(parents=True)
    (run / "bench" / "orcahand-right" / "config.yaml").write_text("joint_roms: {}\n")
    (run / "calib_c1").mkdir()
    (run / "calib_c1" / "calibration.yaml").write_text("motors: {}\n")
    base, train = run / "sessions" / "t-N00-baseline", run / "sessions" / "t-N07-short"
    for s, mount in ((base, None), (train, "pending")):
        s.mkdir(parents=True)
        (s / "plan.json").write_text(json.dumps({"mount": mount, "calibration": "c1", "configs": []}))
    pose(base, "zero")
    for k in range(3):
        pose(train, f"p{k}", str(k).encode())
    (run / "night").mkdir()
    (run / "night" / "t.json").write_text(json.dumps({"sessions": [str(base), str(train)]}))
    (run / "run.yaml").write_text(yaml.safe_dump({
        "rig": RIG, "hand": "ser-1", "started": "2026-12-03T09:00:00+01:00", "tag": "t", "model": "orcahand-right",
        "solve": "remote", "solver_env": {"STUDY_SEGMENTER": "birefnet", "STUDY_PLAIN_SEGMENT": "1"},
        "orcahand_description": "78580a550c30cf03e3",
        "code": CODE}))
    monkeypatch.setenv("ORCA_HOME", str(home))
    return run


def make_worker(tmp_path, name="mac1", lanes=1, description="78580a550c30cf03e3d9", code=CODE,
                masker=lambda env: None, command=None, **kw) -> remote_worker.Worker:
    ssh = tmp_path / "fakessh"
    if not ssh.exists():
        ssh.write_text(FAKE_SSH)
        ssh.chmod(ssh.stat().st_mode | stat.S_IEXEC)
        (tmp_path / "solver.py").write_text(FAKE_SOLVER)
    cmd = (f"env ORCA_HOME={tmp_path / 'pi'} PYTHONPATH={HERE}:{CORE} PYTHONDONTWRITEBYTECODE=1 "
           f"{sys.executable} -m hand_study.remote")
    p = remote_worker.Pi(f"orca@fake-pi", ssh=str(ssh), remote_cmd=cmd)
    solver = tmp_path / "solver.py"
    return remote_worker.Worker(p, tmp_path / "mac" / name, name, lanes=lanes, description=description, code=code,
                                masker=masker, min_free_gb=kw.pop("min_free_gb", 0.0),
                                command=command or (lambda run, sessions: [sys.executable, str(solver), *map(str, sessions)]),
                                **kw)


def settle(w: remote_worker.Worker, rounds: int = 30) -> dict:
    """Rounds until the lanes have nothing left and nothing is left to push."""
    total: dict = {"pulled": 0, "pushed": {}, "archived": []}
    for _ in range(rounds):
        did = w.poll()
        total["pulled"] += did["pulled"]
        for k, v in did["pushed"].items():
            total["pushed"][k] = total["pushed"].get(k, 0) + v
        total["archived"] += did["archived"]
        busy = any(p.poll() is None for ps in w.procs.values() for p in ps)
        if not busy and not did["pulled"] and not did["pushed"] and not any(w.to_push(r) for r in w.local_runs()):
            if not any(w.to_solve(r) for r in w.local_runs()):
                return total
        time.sleep(0.2)
        w.started.clear()                       # a lane that ended is started again at once (here)
    raise AssertionError(f"not settled: {total}")


def test_a_mac_solves_a_pi_run_end_to_end_through_ssh_and_rsync(pi, tmp_path):
    """Baseline first; the training block only once the Pi's night fixed its mount; every result on
    the Pi checked and in place; the photos deleted on the Pi only after the run ended and the Mac
    archived it; the mirror keeps everything."""
    w = make_worker(tmp_path)
    try:
        got = settle(w)
        base = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
        assert got["pulled"] == 1 and got["pushed"] == {"accepted": 1}
        est = json.loads((base / "est.json").read_text())
        assert est["env"] == "birefnet" and est["run"].startswith(str(tmp_path / "mac"))      # the run's settings
        accepted = json.loads((base / "remote.json").read_text())
        assert accepted["worker"] == "mac1" and accepted["solver"]["code"] == CODE
        assert accepted["solver"]["packages"]["python"] and not accepted["solver"]["any_code"]
        assert remote.unsolved_poses(pi) and not list((remote.state_dir() / "leases").glob("*.json"))
        status = remote.run_status(pi)
        assert status["queued"] == 3 and status["waiting_mount"] == 3 and status["connected"]

        plan = pi / "sessions" / "t-N07-short" / "plan.json"                # the night fixes the mount
        plan.write_text(json.dumps({**json.loads(plan.read_text()), "mount": [0.0] * 6}))
        got = settle(w)
        assert got["pulled"] == 3 and got["pushed"] == {"accepted": 3} and not remote.unsolved_poses(pi)
        assert remote.run_status(pi)["text"] == "every pose taken is solved"
        assert not (remote.state_dir() / "incoming" / "mac1").exists() or not any(
            (remote.state_dir() / "incoming" / "mac1").rglob("*.json"))

        assert remote.cleanup() == {} and list(pi.rglob("*.jpg"))         # not archived: nothing deleted
        info = yaml.safe_load((pi / "run.yaml").read_text())
        (pi / "proposed").mkdir()
        (pi / "proposed" / "hardstops.json").write_text("{}")
        (pi / "run.yaml").write_text(yaml.safe_dump({**info, "ended": "2026-12-03T09:40:00+0100", "successful": True}))
        got = settle(w)
        assert got["archived"] == [remote.rel(pi)]
        assert not list(pi.rglob("*.jpg")) and len(list(pi.rglob("est.json"))) == 4 and (pi / "proposed").is_dir()
        mirror = w.local(remote.rel(pi))
        assert len(list(mirror.rglob("*.jpg"))) == 8 and (mirror / "proposed" / "hardstops.json").exists()
        assert all(remote.pose_inputs(d, cache=False)["digest"] == json.loads((d / "remote.json").read_text())["inputs"]
                   for d in mirror.glob("sessions/*/configs/*"))
        assert remote.jobs("mac1")["runs"] == []                           # archived: no more work
    finally:
        w.close()


def test_accept_is_idempotent_and_refuses_stale_or_corrupt_results(pi, tmp_path):
    base = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    name = remote.rel(base)
    inputs = remote.pose_inputs(base)["digest"]
    inbox = remote.state_dir() / "incoming" / "mac1" / name

    def stage(est: bytes):
        inbox.mkdir(parents=True, exist_ok=True)
        (inbox / "est.json").write_bytes(est)
        (inbox / "views.npz").write_bytes(b"v")
        return {"pose": name, "inputs": inputs,
                "files": {"est.json": remote.hashlib.sha256(est).hexdigest(), "views.npz": remote.hashlib.sha256(b"v").hexdigest()}}

    item = stage(b'{"rms_px": 3}')
    (inbox / "est.json").write_bytes(b'{"rms_px": 4}')                      # not what was pushed
    assert remote.accept("mac1", [item], solver=SOLVER)[0]["state"] == "corrupt" and not (base / "est.json").exists()
    item = stage(b'{"rms_px": 3}')
    assert remote.accept("mac1", [item], solver=SOLVER)[0]["state"] == "accepted"
    assert (base / "est.json").read_bytes() == b'{"rms_px": 3}' and not inbox.exists()
    assert remote.accept("mac2", [stage(b'{"rms_px": 5}')], solver=SOLVER)[0]["state"] == "duplicate"    # first one wins
    assert (base / "est.json").read_bytes() == b'{"rms_px": 3}'

    p0 = pi / "sessions" / "t-N07-short" / "configs" / "p0"
    old = remote.pose_inputs(p0)["digest"]
    (pi / "sessions" / "t-N07-short" / "retakes").mkdir()
    shutil.move(p0, pi / "sessions" / "t-N07-short" / "retakes" / "p0-1")      # night.retake, new photos
    pose(pi / "sessions" / "t-N07-short", "p0", b"new")
    item = {"pose": remote.rel(p0), "inputs": old, "files": {"est.json": "0" * 64}}
    assert remote.accept("mac1", [item], solver=SOLVER)[0]["state"] == "stale" and not (p0 / "est.json").exists()
    assert remote.accept("mac1", [{"pose": "rigs/../../etc", "inputs": "x", "files": {"est.json": "0"}}], solver=SOLVER)[0]["state"] == "refused"


def test_leases_keep_two_macs_apart_until_one_goes_away(pi, monkeypatch):
    plan = pi / "sessions" / "t-N07-short" / "plan.json"
    plan.write_text(json.dumps({**json.loads(plan.read_text()), "mount": [0.0] * 6}))
    now = time.time()
    a = [p["pose"] for r in remote.jobs("a", want=2, now=now)["runs"] for p in r["poses"]]
    b = [p["pose"] for r in remote.jobs("b", want=5, now=now)["runs"] for p in r["poses"]]
    assert a[0].endswith("t-N00-baseline/configs/zero") and len(a) == 2      # the baseline first
    assert (remote.state_dir() / "incoming" / "a").is_dir()       # its push target (GNU rsync makes no parents)
    assert len(b) == 2 and not set(a) & set(b)
    assert [p["pose"] for r in remote.jobs("a", want=2, now=now + 60)["runs"] for p in r["poses"]] == a   # renewed
    later = now + 60 + remote.LEASE_S + 1                                     # a went away
    assert set(a) <= {p["pose"] for r in remote.jobs("b", want=5, now=later)["runs"] for p in r["poses"]}
    status = remote.run_status(pi, now=later)
    assert status["connected"] and [w["name"] for w in status["workers"]] == ["b"]


def test_without_a_mac_the_console_says_the_poses_wait(pi):
    status = remote.run_status(pi)
    assert status == {**status, "queued": 4, "waiting_mount": 3, "connected": False, "lanes": 0}
    assert status["text"].startswith("waiting for a Mac to solve: 4 poses queued")
    remote.heartbeat("mac1", {"lanes": 2, "problem": "run 20261203 was taken with rig code abc", "refuse": [remote.rel(pi)]})
    assert remote.run_status(pi)["text"].startswith("mac1 is connected but not solving: run 20261203 was taken with rig code abc")


def test_a_mac_with_another_description_does_not_solve_and_says_why(pi, tmp_path):
    w = make_worker(tmp_path, description="1111111aaaaaaa")
    try:
        w.poll()
        w.poll()
        assert not w.procs and not (w.mirror / "rigs" / RIG / "runs" / "ser-1" / "20261203-090000" / "sessions").exists()
        assert "orcahand_description" in remote.run_status(pi)["text"]
        assert not list((remote.state_dir() / "leases").glob("*.json"))      # its leases went: another Mac may
    finally:
        w.close()


def test_a_worker_killed_mid_way_picks_up_where_it_was(pi, tmp_path):
    """Solved here but never pushed, and a lock a killed lane left: the next worker clears the lock,
    solves the pose and pushes both."""
    w = make_worker(tmp_path)
    plan = pi / "sessions" / "t-N07-short" / "plan.json"
    plan.write_text(json.dumps({**json.loads(plan.read_text()), "mount": [0.0] * 6}))
    j = w.pi.call("jobs", "--worker", "mac1", "--want", "6")
    w.pi_home = j["pi"]["home"]
    w.pi.pull(w.pi_home, [f for fs in j["rigs"].values() for f in fs], w.mirror)
    assert sum(w.take(r) for r in j["runs"]) == 4
    w.tend_lanes(j)                                 # solved here ...
    for ps in w.procs.values():
        for p in ps:
            p.wait()
    w.procs.clear()                                 # ... and "killed": nothing pushed
    mirror = w.local(remote.rel(pi))
    solved = sorted(mirror.glob("sessions/*/configs/*/est.json"))
    assert len(solved) == 4 and not list(pi.glob("sessions/*/configs/*/est.json"))
    (solved[0].parent / "views.npz").unlink()       # one pose's lane killed mid-solve: its lock left
    solved[0].unlink()
    (solved[0].parent / "est.json.lock").touch()
    w.close()
    w2 = make_worker(tmp_path)
    try:
        assert not list(mirror.rglob("est.json.lock"))
        settle(w2)
        assert not remote.unsolved_poses(pi)
    finally:
        w2.close()


def test_a_failed_solve_is_tried_again_here_then_reported_once(pi, tmp_path):
    base = pi / "sessions" / "t-N00-baseline"
    shutil.rmtree(base / "configs" / "zero")
    pose(base, "zero", meta='{"fail": true}')
    w = make_worker(tmp_path)
    try:
        settle(w)
        assert (base / "configs" / "zero" / "est.json.error").exists()
        tries = json.loads((w.local(remote.rel(base)) / "configs" / "zero" / remote_worker.TRIES).read_text())
        assert len(tries["errors"]) == remote_worker.RETRIES and "no hand in view" in tries["errors"][0]["error"]
        assert "zero" not in [p["pose"].rsplit("/", 1)[-1] for r in remote.jobs("mac1")["runs"] for p in r["poses"]]
    finally:
        w.close()


def test_no_run_starts_without_room_for_its_photos(pi, monkeypatch):
    monkeypatch.setattr(remote, "free_gb", lambda path=None: 1.5)
    why = remote.free_space_problem()
    assert why.startswith("only 1.5 GB free on this computer, a run needs 10 GB") and "1 run's photos wait" in why
    monkeypatch.setenv(remote.MIN_FREE_ENV, "1")
    assert remote.free_space_problem() is None


def test_run_hand_records_a_remote_run_and_starts_no_workers(tmp_path, monkeypatch):
    from hand_study import run_hand
    run = tmp_path / "run"
    (run / "night").mkdir(parents=True)
    (run / "run.yaml").write_text(yaml.safe_dump({"tag": "t", "model": "orcahand-right", "hand": "h"}))
    (run / "night" / "t.json").write_text(json.dumps({"sessions": [], "steps": []}))
    monkeypatch.setenv(remote.SOLVE_ENV, "remote")
    monkeypatch.delenv("STUDY_SEGMENTER", raising=False)     # the run's --segmenter is what counts
    monkeypatch.setenv("STUDY_PLAIN_SEGMENT", "1")
    monkeypatch.setenv(remote.CODE_ENV, "abc1234")
    started = []
    monkeypatch.setattr(run_hand, "check_segmenter", lambda env: started.append("segmenter"))
    monkeypatch.setattr(run_hand.subprocess, "Popen", lambda *a, **k: started.append(a))

    class Done:
        returncode = 0
    monkeypatch.setattr(run_hand.subprocess, "run", lambda *a, **k: Done())
    monkeypatch.setattr(run_hand, "finish", lambda run, rc: {"successful": False, "why": "test", "recorded": [], "missing": []})
    monkeypatch.setattr(run_hand, "after_finish_pose", lambda state, complete: False)
    run_hand.go(run, 3, "birefnet:2048", 1.0)
    info = yaml.safe_load((run / "run.yaml").read_text())
    assert not started and info["solve"] == "remote" and info["code"] == "abc1234"
    assert info["solver_env"] == {"STUDY_PLAIN_SEGMENT": "1", "STUDY_SEGMENTER": "birefnet:2048"}


def _night(tmp_path, monkeypatch, run: Path):
    from hand_study import night
    monkeypatch.setattr(night, "STUDY", run)
    monkeypatch.setattr(night.time, "sleep", lambda s: None)
    monkeypatch.setattr(night, "beat", lambda *a: None)
    n = night.Night.__new__(night.Night)
    n.tag, n.remote, n.deadline = "t", True, time.time() + 3600
    n.spec = {"steps": [{"name": "mount", "kind": "mount", "from": str(run / "sessions" / "t-N00-baseline")},
                        {"name": "N07-short", "kind": "collect", "session": str(run / "sessions" / "t-N07-short")}]}
    n.state, n.saved, n.logged = {"done": {}}, [], []
    n.save = lambda **kv: (n.state.update(kv), n.saved.append(kv))
    n.log, n.note = n.logged.append, lambda *a: None
    n.check_workers = lambda: None
    n.progress_tick = lambda: None
    return night, n


def test_a_remote_run_defers_its_mount_and_checks_it_before_any_fit(pi, tmp_path, monkeypatch):
    """No Mac within MOUNT_DEFER_S: the photos go on; the mount gate runs once the baseline is solved,
    before the fit waits for the solves, and the wait for the Mac does not eat the deadline."""
    night, n = _night(tmp_path, monkeypatch, pi)
    clock = [1000.0]
    monkeypatch.setattr(night.time, "time", lambda: clock[0])
    monkeypatch.setattr(night.time, "sleep", lambda s: clock.__setitem__(0, clock[0] + s))
    n.deadline = 1000.0 + 3600
    fixed = []
    n.fix_mount = lambda step, e: fixed.append(step["name"])
    n.mount(n.spec["steps"][0])
    assert n.state["mount_deferred"] == "mount" and not fixed and n.deadline > 1000.0 + 3600
    n.deferred_mount(wait=False)                          # not solved yet: the run goes on
    assert not fixed
    zero = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    waits = []

    def solved_later(s):
        waits.append(s)
        clock[0] += s
        if len(waits) == 50:                              # the Mac comes back after ~8 min
            (zero / "est.json").write_text(json.dumps({"mount": [0.0] * 6, "rms_px": 3.0}))
    monkeypatch.setattr(night.time, "sleep", solved_later)
    before = n.deadline
    with pytest.raises(StopIteration):
        def done_after_mount(*a):
            raise StopIteration
        n.fix_mount = lambda step, e: (fixed.append(step["name"]), done_after_mount())
        n.wait_for_solves([pi / "sessions" / "t-N07-short"], "ranges")
    assert fixed == ["mount"] and n.deadline >= before + 50 * 10 - 1


def test_a_remote_wait_for_solves_has_no_time_limit(pi, tmp_path, monkeypatch):
    night, n = _night(tmp_path, monkeypatch, pi)
    clock = [0.0]
    monkeypatch.setattr(night.time, "time", lambda: clock[0])
    train = pi / "sessions" / "t-N07-short"

    def tick(s):
        clock[0] += s
        if clock[0] > 5 * 3600:                           # five hours later a Mac solves them
            for d in train.glob("configs/*"):
                (d / "est.json").write_text("{}")
    monkeypatch.setattr(night.time, "sleep", tick)
    n.wait_for_solves([train], "ranges")
    assert clock[0] > 5 * 3600 and any("waiting for a Mac to solve" in x for x in n.logged)


def _end(run: Path, **kv) -> None:
    info = yaml.safe_load((run / "run.yaml").read_text())
    (run / "run.yaml").write_text(yaml.safe_dump({**info, **kv}))


def test_a_run_killed_without_a_verdict_is_over_and_its_unsolvable_poses_are_archived(pi, tmp_path, monkeypatch):
    """A Stop (its process group killed) leaves no `ended`: a dead runner_pid is the end. A run over
    before its mount came (a mount stop) still settles: the poses waiting for the mount are archived
    with their photos, not waited for, and the Pi deletes only what the Mac holds."""
    _end(pi, runner_pid=2 ** 22 + 12345)                      # no such process
    assert remote.ended(pi) and not remote.settled(pi)        # the baseline is still to solve
    _end(pi, runner_pid=os.getpid())
    me = Path(f"/proc/{os.getpid()}/cmdline")                 # Linux: this process's own command line
    mark = me.read_bytes().split(b"\0")[0] if me.exists() else b"python"
    monkeypatch.setattr(remote, "RUNNER_MARKS", (mark,))       # this process "runs" it
    assert not remote.ended(pi)
    monkeypatch.setattr(remote, "boot_id", lambda: "boot-2")
    _end(pi, runner_boot="boot-1")                            # recorded before a reboot: that pid is another
    assert remote.ended(pi)
    _end(pi, runner_pid=2 ** 22 + 12345)
    w = make_worker(tmp_path)
    try:
        got = settle(w)
        assert got["pushed"] == {"accepted": 1} and got["archived"] == [remote.rel(pi)]
        assert not list(pi.rglob("*.jpg"))                     # the 3 never-solved poses' photos too
        mirror = w.local(remote.rel(pi))
        assert len(list(mirror.rglob("*.jpg"))) == 8           # all of them are here
        assert remote.run_status(pi)["queued"] == 0
    finally:
        w.close()


def test_the_pi_deletes_only_the_photos_the_archiving_mac_holds(pi):
    """A Mac reports what it holds; anything else (another Mac's poses, a look it never saw) stays."""
    _end(pi, ended="2026-12-03T10:00:00+0100")
    for d in pi.glob("sessions/*/configs/*"):
        (d / "est.json").write_text("{}")
    base = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    holding = {base.relative_to(pi).as_posix(): remote.pose_inputs(base)["digest"],
               "sessions/t-N07-short/configs/p0": "0" * 64}                    # not what is here
    res = remote.archived("mac1", remote.rel(pi), holding)["cleanup"]
    assert res["deleted"] == 2 and len(res["kept"]) == 3 and not photo_names(base)
    assert photo_names(pi / "sessions" / "t-N07-short" / "configs" / "p0")


def photo_names(d: Path) -> list[str]:
    return sorted(p.name for p in d.glob("*.jpg"))


def test_a_run_one_mac_refuses_does_not_stop_it_solving_the_others(pi, tmp_path):
    other = pi.parent / "20261203-100000"
    shutil.copytree(pi, other)
    _end(other, started="2026-12-03T10:00:00+01:00", orcahand_description="1111111aaaaaaa")
    now = time.time()
    got = remote.jobs("mac1", want=6, info={"refuse": [remote.rel(other)], "problem": "another description"}, now=now)
    poses = {r["run"]: [p["pose"] for p in r["poses"]] for r in got["runs"]}
    assert poses[remote.rel(pi)] and not poses[remote.rel(other)]
    assert remote.run_status(other, now=now)["text"].startswith("mac1 is connected but not solving: another description")
    assert remote.run_status(pi, now=now)["text"].startswith("solving on mac1")


def test_a_result_for_a_pose_taken_again_meanwhile_is_stale_and_writes_nothing(pi, monkeypatch):
    """night.retake moves the pose away between accept's checks: no folder is made again for it."""
    base = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    name, digest = remote.rel(base), remote.pose_inputs(base)["digest"]
    inbox = remote.state_dir() / "incoming" / "mac1" / name
    inbox.mkdir(parents=True)
    (inbox / "est.json").write_bytes(b"{}")
    real = remote.pose_inputs

    def moved_meanwhile(pose, cache=True):
        if not cache:                                      # the second look, just before the results go in
            shutil.move(str(base), str(base.parent.parent / "retakes-zero-1"))
        return real(pose, cache)
    monkeypatch.setattr(remote, "pose_inputs", moved_meanwhile)
    out = remote.accept("mac1", [{"pose": name, "inputs": digest,
                                  "files": {"est.json": remote.hashlib.sha256(b"{}").hexdigest()}}], solver=SOLVER)
    assert out[0]["state"] == "stale" and not base.exists()


def test_a_macs_lane_never_tries_a_failed_pose_again(tmp_path, monkeypatch):
    from hand_study import worker
    s = tmp_path / "s"
    pose(s, "a")
    pose(s, "b")
    (s / "plan.json").write_text(json.dumps({"mount": [0.0] * 6}))
    (s / "configs" / "a" / "est.json.error").write_text("boom")
    assert [d.name for _, d in worker.pending([s])] == ["a", "b"]     # the console's own workers do
    monkeypatch.setattr(worker, "SKIP_ERRORS", True)
    assert [d.name for _, d in worker.pending([s])] == ["b"]


# ---- the second review: retries, failing Macs, versions, the operator's Continue, starts ----------

def _fix_mount(run: Path) -> None:
    plan = run / "sessions" / "t-N07-short" / "plan.json"
    plan.write_text(json.dumps({**json.loads(plan.read_text()), "mount": [0.0] * 6}))


def _stage(name: str, inputs: str, files: dict[str, bytes], worker: str = "mac1") -> dict:
    inbox = remote.state_dir() / "incoming" / worker / name
    inbox.mkdir(parents=True, exist_ok=True)
    for n, data in files.items():
        (inbox / n).write_bytes(data)
    return {"pose": name, "inputs": inputs, "files": {n: remote.hashlib.sha256(d).hexdigest() for n, d in files.items()}}


SOLVER = {"code": CODE, "orcahand_description": "78580a550c30cf03e3d9"}


def test_a_good_result_replaces_a_failed_one_and_the_code_must_match(pi):
    base = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    name, digest = remote.rel(base), remote.pose_inputs(base)["digest"]
    err = _stage(name, digest, {"est.json.error": b"MPS out of memory"})
    assert remote.accept("mac1", [err], solver=SOLVER)[0]["state"] == "accepted"
    assert remote.accept("mac1", [_stage(name, digest, {"est.json.error": b"again"})], solver=SOLVER)[0]["state"] == "duplicate"
    other = _stage(name, digest, {"est.json": b'{"rms_px": 2.5}', "views.npz": b"v"}, "mac2")
    out = remote.accept("mac2", [other], solver={**SOLVER, "code": "1234567deadbeef"})[0]
    assert out["state"] == "refused" and "rig code 1234567deadb" in out["why"]
    assert not (remote.state_dir() / "incoming" / "mac2" / name).exists()          # nothing left behind
    out = remote.accept("mac2", [_stage(name, digest, {"est.json": b'{"rms_px": 2.5}', "views.npz": b"v"}, "mac2")],
                        solver={**SOLVER, "code": CODE + "-dirty"})[0]
    assert out["state"] == "refused"                                                 # local changes: not the run's
    good = _stage(name, digest, {"est.json": b'{"rms_px": 2.5}', "views.npz": b"v"}, "mac2")
    assert remote.accept("mac2", [good], solver={**SOLVER, "code": "1234567deadbeef", "any_code": True})[0]["state"] == "accepted"
    assert (base / "est.json").exists() and not (base / "est.json.error").exists()
    assert list(base.glob("est.json.error.replaced-*"))
    rec = json.loads((base / "remote.json").read_text())
    assert rec["worker"] == "mac2" and rec["solver"]["any_code"] and rec["replaced"] == "est.json.error"


def test_same_commit_takes_nothing_unknown_or_dirty_as_the_same():
    assert remote.same_commit("c0ffee1234", "c0ffee1")
    assert not remote.same_commit(None, "c0ffee1") and not remote.same_commit("c0ffee1", None)
    assert not remote.same_commit("c0ffee1234-dirty", "c0ffee1234")
    assert not remote.same_commit("c0ffee", "c0ffee")                 # too short to tell


def test_git_commit_says_dirty_with_local_changes(tmp_path):
    import subprocess
    repo = tmp_path / "repo"
    repo.mkdir()
    git = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t", "-c", "commit.gpgsign=false"]
    subprocess.run([*git[:3], "init", "-q"], check=True)
    (repo / "a.py").write_text("x = 1\n")
    subprocess.run([*git, "add", "a.py"], check=True)
    subprocess.run([*git, "commit", "-q", "-m", "a"], check=True)
    clean = remote_worker.git_commit(repo)
    assert clean and "dirty" not in clean
    (repo / "new.txt").write_text("untracked: does not count\n")
    assert remote_worker.git_commit(repo) == clean
    (repo / "a.py").write_text("x = 2\n")
    assert remote_worker.git_commit(repo) == clean + "-dirty"
    assert remote_worker.git_commit(tmp_path / "nothing") is None


def test_a_mac_on_other_code_does_not_solve_unless_told_and_then_says_so(pi, tmp_path, capsys):
    w = make_worker(tmp_path, code=CODE + "-dirty")
    try:
        w.poll()
        w.poll()                                                   # the Pi is told at the next call
        assert not w.procs and "rig code" in remote.run_status(pi)["text"]
    finally:
        w.close()
    w = make_worker(tmp_path, code=None, any_code=True)
    try:
        settle(w)
        assert "SOLVING ANYWAY (--any-code)" in capsys.readouterr().out
        rec = json.loads((pi / "sessions" / "t-N00-baseline" / "configs" / "zero" / "remote.json").read_text())
        assert rec["solver"]["any_code"] and rec["solver"]["code"] is None
    finally:
        w.close()


def test_a_mac_whose_masker_does_not_load_takes_nothing_and_the_console_says_why(pi, tmp_path):
    w = make_worker(tmp_path, masker=lambda env: "the mask model (default) does not load here: OSError: no weights")
    try:
        did = w.poll()
        assert did["pulled"] == 0 and not w.procs
        assert not list((remote.state_dir() / "leases").glob("*.json"))
        status = remote.run_status(pi)
        assert not status["connected"] and status["text"].startswith("mac1 is connected but not solving: the mask model")
        assert "not solving" in remote.solver_problem()
    finally:
        w.close()
    w = make_worker(tmp_path, name="mac2", min_free_gb=1e9)
    try:
        w.poll()
        assert not w.procs and any("GB free on this Mac" in (x.get("problem") or "") for x in remote.workers())
    finally:
        w.close()


def test_a_run_s_own_masker_settings_are_checked_before_its_poses_are_solved(pi, tmp_path):
    seen = []

    def masker(env):
        seen.append(env.get("STUDY_SEGMENTER"))
        return "the mask model (birefnet) does not load here: boom" if env.get("STUDY_PLAIN_SEGMENT") else None
    w = make_worker(tmp_path, masker=masker)
    try:
        w.poll()
        assert seen == ["birefnet", "birefnet"] and not w.procs
        w.poll()                                                   # refused now: its leases go
        assert not list((remote.state_dir() / "leases").glob("*.json"))
        assert "does not load here: boom" in remote.run_status(pi)["text"]
    finally:
        w.close()


def test_lanes_that_keep_dying_free_the_run_for_another_mac(pi, tmp_path, monkeypatch):
    w = make_worker(tmp_path, command=lambda run, sessions: [sys.executable, "-c", "raise SystemExit(3)"])
    try:
        for _ in range(remote_worker.LANE_DEATHS * 2):
            w.poll()
            for ps in w.procs.values():
                for p in ps:
                    p.wait()
            w.started.clear()
            if remote.rel(pi) in w.failing:
                break
        assert "its solve lanes died 3 times" in w.failing[remote.rel(pi)][0]
        w.poll()                                                   # the Pi is told: the leases go
        assert not list((remote.state_dir() / "leases").glob("*.json"))
        assert "is connected but not solving: its solve lanes died" in remote.run_status(pi)["text"]
        w.failing[remote.rel(pi)] = (w.failing[remote.rel(pi)][0], time.time() - 1)   # HOLD_S later
        assert remote.rel(pi) not in w.problems
    finally:
        w.close()


def test_retry_on_the_pi_has_a_failed_pose_solved_again(pi, tmp_path, monkeypatch):
    flag = tmp_path / "fail-all"
    flag.touch()
    monkeypatch.setenv("FAKE_FAIL", str(flag))
    base = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    w = make_worker(tmp_path)
    try:
        settle(w)
        assert (base / "est.json.error").exists() and not (base / "est.json").exists()
        flag.unlink()                                              # the Mac fixed (weights, memory)
        out = remote.main(["retry", "--run", remote.rel(pi)])
        assert out == 0 and not (base / "est.json.error").exists() and list(base.glob("est.json.error.retried-*"))
        settle(w)
        assert (base / "est.json").exists() and not (base / "est.json.error").exists()
        assert json.loads((base / "remote.json").read_text())["files"].keys() == {"est.json", "views.npz"}
    finally:
        w.close()


def test_a_run_resumed_after_its_archive_is_archived_again(pi, tmp_path, monkeypatch):
    _fix_mount(pi)
    _end(pi, ended="2026-12-03T10:00:00+0100")
    w = make_worker(tmp_path)
    try:
        assert settle(w)["archived"] == [remote.rel(pi)]
        info = yaml.safe_load((pi / "run.yaml").read_text())
        info.pop("ended")
        (pi / "run.yaml").write_text(yaml.safe_dump(info))         # resumed ...
        pose(pi / "sessions" / "t-N07-short", "p9", b"9")           # ... and it took one more pose
        got = settle(w)
        assert got["pulled"] == 1 and not remote.unsolved_poses(pi)
        state = json.loads((pi / remote.RUN_STATE).read_text())
        assert "archived" not in state and state["archived_before"]
        _end(pi, ended="2026-12-03T11:00:00+0100")
        assert settle(w)["archived"] == [remote.rel(pi)] and not list(pi.rglob("*.jpg"))
        assert len(list(w.local(remote.rel(pi)).rglob("*.jpg"))) == 10
    finally:
        w.close()


def test_one_worker_per_mirror_and_two_hosts_alike_are_two_workers(pi, tmp_path):
    w = make_worker(tmp_path)
    try:
        with pytest.raises(SystemExit, match="another orca-rig-worker uses"):
            make_worker(tmp_path)
    finally:
        w.close()
    a, b = remote_worker.worker_id(tmp_path / "m1"), remote_worker.worker_id(tmp_path / "m2")
    assert a != b and remote_worker.worker_id(tmp_path / "m1") == a


def test_leases_and_heartbeats_are_not_written_at_every_call(pi, monkeypatch):
    _fix_mount(pi)
    writes = []
    real = remote.write_json
    monkeypatch.setattr(remote, "write_json", lambda path, data, mkdir=True: (writes.append(Path(path).parent.name),
                                                                              real(path, data, mkdir)))
    now = time.time()
    remote.jobs("a", want=2, now=now)
    first = list(writes)
    assert first.count("leases") == 2 and first.count("workers") == 1
    writes.clear()
    remote.jobs("a", want=2, now=now + 10)                         # 10 s later: nothing written again
    assert writes == []
    remote.jobs("a", want=2, now=now + remote.RENEW_S + 1)
    assert writes.count("leases") == 2 and writes.count("workers") == 1


def test_no_remote_run_starts_without_a_mac_that_solves_with_the_deployed_code(pi, monkeypatch):
    monkeypatch.setenv(remote.SOLVE_ENV, "remote")
    monkeypatch.setenv(remote.CODE_ENV, CODE)
    monkeypatch.setattr(remote, "free_space_problem", lambda *a, **k: None)
    assert remote.start_problem().startswith("no Mac is connected to solve its photos")
    remote.heartbeat("mac1", {"code": "1234567deadbeef", "description": "78580a550c30cf03e3d9"})
    assert "mac1 has rig code 1234567deadb" in remote.start_problem()
    remote.heartbeat("mac1", {"code": "1234567deadbeef", "description": "78580a550c30cf03e3d9", "any_code": True})
    from visual_calibration.hand_model import provenance
    if provenance().get("orcahand_description", "").startswith("78580a5"):
        assert remote.start_problem() is None
    assert remote.solver_problem(code=CODE, description=None) is None
    remote.heartbeat("mac1", {"code": CODE, "refuse": [remote.ALL], "problem": "only 2.0 GB free on this Mac"})
    assert remote.solver_problem(code=CODE).endswith("not solving: only 2.0 GB free on this Mac")
    assert remote.start_problem(need_mac=False) is None             # a check may queue for a Mac
    monkeypatch.delenv(remote.CODE_ENV)
    monkeypatch.delenv(remote.DEPLOYED_ENV, raising=False)
    assert "rig code version is unknown" in remote.start_problem(need_mac=False)
    monkeypatch.setenv(remote.SOLVE_ENV, "")
    assert remote.start_problem() is None                           # solved here: no Mac needed


def test_a_long_wait_for_a_mac_moves_nothing_until_the_operator_says_continue(pi, tmp_path, monkeypatch):
    from hand_study import hw, run_hand
    night, n = _night(tmp_path, monkeypatch, pi)
    monkeypatch.setattr(hw, "PAUSE", hw.Pause(pi / "night", "t"))
    clock = [0.0]
    monkeypatch.setattr(night.time, "time", lambda: clock[0])
    train = pi / "sessions" / "t-N07-short"
    ticks, asked = [], []
    n.progress_tick = lambda: ticks.append(clock[0])

    def tick(s):
        clock[0] += s
        if 3600 < clock[0] < 3700:                                 # an hour later the Mac solves them
            for d in train.glob("configs/*"):
                (d / "est.json").write_text("{}")
        p = run_hand.paused(pi)
        if p and not asked:                                        # the page shows it; the operator answers
            asked.append(p)
            clock[0] += 300
            run_hand.resume(pi, p["id"])
    monkeypatch.setattr(night.time, "sleep", tick)
    n.wait_for_solves([train], "ranges")
    assert asked and asked[0]["kind"] == "continue" and asked[0]["waited_s"] >= 3000
    assert ticks and max(ticks) < night.REMOTE_HOLD_S + 60          # no progress pose after the hold began
    assert not run_hand.paused(pi) and any("Continue from the operator" in x for x in n.logged)
    clock[0] = 10_000.0                                            # a short wait asks nothing
    asked.clear()
    n.wait_for_solves([train], "ranges")
    assert not asked


def test_a_mac_solving_steadily_is_not_a_wait_and_asks_no_continue(pi, tmp_path, monkeypatch):
    """Only a stall (no result for REMOTE_HOLD_S) asks for Continue: a Mac that solves a pose every
    4 min through a 40-min tail keeps the progress poses going and the run never stops for it."""
    from hand_study import hw, run_hand
    night, n = _night(tmp_path, monkeypatch, pi)
    monkeypatch.setattr(hw, "PAUSE", hw.Pause(pi / "night", "t"))
    clock = [0.0]
    monkeypatch.setattr(night.time, "time", lambda: clock[0])
    train = pi / "sessions" / "t-N07-short"
    for k in range(3, 10):
        pose(train, f"p{k}", str(k).encode())
    todo = sorted(train.glob("configs/*"))
    ticks = []
    n.progress_tick = lambda: ticks.append(clock[0])

    def tick(s):
        clock[0] += s
        for d in todo[:int(clock[0] // 240)]:
            (d / "est.json").write_text("{}")
        assert not run_hand.paused(pi), "asked for Continue while the Mac was solving"
    monkeypatch.setattr(night.time, "sleep", tick)
    n.wait_for_solves([train], "ranges")
    assert clock[0] >= 9 * 240 and max(ticks) >= 9 * 240 - 30 and not n.need_continue


def test_after_a_long_wait_a_failure_s_end_pose_waits_for_continue(pi, tmp_path, monkeypatch):
    """A deferred mount waited 3 h, then the baseline came back failed: the run ends, but its
    "rock on" end pose waits for the operator's Continue like any other move."""
    from hand_study import hw, progress_pose
    night, n = _night(tmp_path, monkeypatch, pi)
    monkeypatch.setattr(hw, "PAUSE", hw.Pause(pi / "night", "t"))
    clock = [0.0]
    monkeypatch.setattr(night.time, "time", lambda: clock[0])
    zero = pi / "sessions" / "t-N00-baseline" / "configs" / "zero"
    n.state["mount_deferred"] = "mount"

    def tick(s):
        clock[0] += s
        if clock[0] > 3 * 3600:
            (zero / "est.json.error").write_text("Traceback\nRuntimeError: MPS backend out of memory")
    monkeypatch.setattr(night.time, "sleep", tick)
    with pytest.raises(night.Abort, match="could not be solved"):
        n.wait_for_solves([pi / "sessions" / "t-N07-short"], "ranges")
    assert n.need_continue >= 3 * 3600 - 60
    asked = []

    def continued(waited, what):
        asked.append(what)
        raise StopIteration                                    # nothing after it here
    n.operator_continue = continued
    n.pose_stage, n.pose_held = "open", False
    n.torque_off_seen = lambda what: False
    with pytest.raises(StopIteration):
        n.show_progress("rock")
    assert asked == ["before the hand's rock pose"]


def test_a_mac_whose_solves_all_fail_alike_stops_solving_and_keeps_the_errors(pi, tmp_path, monkeypatch):
    _fix_mount(pi)
    flag = tmp_path / "fail-all"
    flag.touch()
    monkeypatch.setenv("FAKE_FAIL", str(flag))
    monkeypatch.setattr(remote_worker, "RETRY_WAIT_S", (3600.0, 3600.0))    # not tried again yet
    w = make_worker(tmp_path, lanes=2)
    try:
        for _ in range(10):
            w.poll()
            for ps in w.procs.values():
                for p in ps:
                    p.wait()
            w.started.clear()
            if remote.rel(pi) in w.failing:
                break
        assert "solves keep failing here alike" in w.failing[remote.rel(pi)][0]
        w.poll()
        assert not list(pi.rglob("est.json.error"))                # nothing final sent to the Pi
        assert "not solving: its solves keep failing" in remote.run_status(pi)["text"]
    finally:
        w.close()


def test_a_checkout_that_changes_under_the_worker_is_checked_again(pi, tmp_path):
    now = [CODE]
    w = make_worker(tmp_path, code_of=lambda: now[0])
    try:
        w.poll()
        assert w.procs
        now[0] = CODE + "-dirty"                                  # an edit in the worktree
        w.poll()
        w.poll()
        assert w.code == CODE + "-dirty" and not w.procs and "rig code" in remote.run_status(pi)["text"]
    finally:
        w.close()


def test_remote_s_json_helpers_are_paths_with_none_for_missing_and_a_temp_file_per_thread(tmp_path, monkeypatch):
    """Review 4 Dec: remote re-implemented paths' JSON helpers, and both named the temp file by pid only, so two
    threads of one process writing one path shared it. One pair now; remote keeps None for a missing file."""
    import threading
    from hand_study import paths
    target = tmp_path / "a" / "b.json"
    assert remote.read_json(target) is None and paths.read_json(target) == {}
    remote.write_json(target, {"x": 1})                    # its folder made, as before
    assert remote.read_json(target) == paths.read_json(target) == {"x": 1}
    with pytest.raises(FileNotFoundError):
        remote.write_json(tmp_path / "gone" / "c.json", {}, mkdir=False)
    names, errors, real, both = set(), [], Path.write_text, threading.Barrier(2, timeout=5)

    def noted(self, *a, **k):
        names.add(self.name)
        both.wait()                                        # the two writes at once
        return real(self, *a, **k)

    def write(i):
        try:
            remote.write_json(target, {"t": i})
        except Exception as e:                             # one temp file: the second replace finds none
            errors.append(e)
    monkeypatch.setattr(Path, "write_text", noted)
    threads = [threading.Thread(target=write, args=(i,)) for i in range(2)]
    for t in threads:
        t.start()
    for t in threads:
        t.join()
    assert errors == [] and len(names) == 2 and remote.read_json(target) in ({"t": 0}, {"t": 1})
    assert [p.name for p in target.parent.iterdir()] == ["b.json"]
