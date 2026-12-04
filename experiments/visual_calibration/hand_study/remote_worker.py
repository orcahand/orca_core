"""The Mac's side of remote solving (hand_study.remote): pull the rig's photos from the Pi over SSH,
solve them here with the solver and mask code the console's own workers run (hand_study.worker,
BiRefNet), push the results back, and keep each run's photos once the Pi has deleted its copy.

    orca-rig-worker --pi orca-pi.local [--user orca] [--lanes 2] [--mirror ~/orca_rig_worker/orca-pi.local]
    python -m hand_study.remote_worker --pi orca-pi.local --once        # one round, then exit

Every POLL_S: `jobs` on the Pi (its CLI hand_study.remote, through `ssh <pi> ~/rig/bin/rig-remote`),
the rig's and runs' small files pulled with rsync into the mirror (an ORCA_HOME of its own: the Pi's
folders under the same relative paths), the poses leased to this worker pulled into a staging folder,
every file checked against its sha256 and only then moved into place; `lanes` solve processes per
run (hand_study.worker --follow, the run's own STUDY_* settings from its run.yaml); each solved pose
pushed into the Pi's remote/incoming/<worker>/ and `accept`ed. A run that ended and is settled is
pulled whole without its photos (fits, logs) and reported `archived`: the Pi deletes its photos, the
mirror keeps them. Everything is in files: the worker can be killed and started again at any point
(a pose solved but not pushed is pushed next round; a lock left by a killed lane is cleared at the
start). The Pi unreachable (the Mac away, asleep): the lanes go on with what they have, the pushes
wait. A run taken with another orcahand_description or rig code than this Mac's (or from a checkout
with local changes, or one whose commit is not known) is not solved here (said to the Pi, shown in
its console) unless allowed (--any-code, --any-description: logged, and recorded with each result).

Before it takes any pose the worker checks it can solve: the mask model loads with the run's
settings and the mirror's disk has room (MIN_FREE_GB); otherwise it tells the Pi it cannot (its
leases go, the console says why) and checks again every PREFLIGHT_S. A pose whose solve failed is
solved again here (RETRIES) before its error is sent; lanes that keep dying (LANE_DEATHS) make the
run "not solved here" for HOLD_S, its poses free for another Mac.
"""

from __future__ import annotations

import argparse
import fcntl
import importlib.metadata
import json
import os
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import uuid
from pathlib import Path

from hand_study import remote

POLL_S = 10.0
REMOTE_CMD = "~/rig/bin/rig-remote"
HERE = Path(__file__).resolve().parents[1]            # experiments/visual_calibration
LOCK = "est.json.lock"
RESTART_S = 60.0                                      # a lane that died is started again at most this often
LANE_DEATHS = 3                                       # lanes of a run dying this often within DEATHS_S ...
DEATHS_S = 1800.0
HOLD_S = 600.0                                        # ... make it not solved here this long
RETRIES = 2                                           # a failed pose solved again this often before its error goes
RETRY_WAIT_S = (30.0, 300.0)                          # ... this long after each failure (a Mac that recovers)
SICK_N, SICK_S = 3, 600.0                             # poses of a run failing alike this often within SICK_S: this
SICK_EVERY_S = 3600.0                                 # Mac stops solving it for HOLD_S (at most once in this)
TRIES = "remote_tries.json"                           # a pose's failed tries here
MIN_FREE_GB = 5.0                                     # the mirror's disk: no poses taken below this
PREFLIGHT_S = 600.0                                   # a failed preflight is checked again this often
DEFAULT_SOLVER_ENV = {"STUDY_SEGMENTER": "birefnet"}  # what a run solves with unless it says (run_hand's default)
PACKAGES = ("torch", "torchvision", "transformers", "timm", "opencv-python", "opencv-python-headless",
            "opencv-contrib-python", "numpy", "scipy", "pillow", "huggingface-hub")
DROP_ENV = ("ORCA_UI_PID", "ORCA_RIG_ID", "ORCA_UI", remote.SOLVE_ENV, "STUDY_RUN", "STUDY_ROM_CONFIG")


def log(msg: str) -> None:
    print(f"{time.strftime('%H:%M:%S')} {msg}", flush=True)


class PiError(RuntimeError):
    """The Pi could not be reached, or answered with an error."""


class Pi:
    """The Pi over SSH: its CLI (hand_study.remote) and rsync both ways (Mac -> Pi connections only)."""

    def __init__(self, target: str, ssh: str = "ssh", remote_cmd: str = REMOTE_CMD, rsync: str = "rsync",
                 timeout_s: float = 120.0, control_dir: Path | None = None):
        self.target, self.remote_cmd, self.rsync, self.timeout_s = target, remote_cmd, rsync, timeout_s
        self.ssh = [*shlex.split(ssh), "-o", "BatchMode=yes", "-o", "ConnectTimeout=10",
                    "-o", "ServerAliveInterval=15", "-o", "ServerAliveCountMax=4"]
        # One SSH connection for a round's calls (no new login each); a socket path is at most 103
        # bytes on macOS (%C: 40 hex), so a longer folder goes without.
        if control_dir is not None and len(str(control_dir)) + 41 < 104:
            Path(control_dir).mkdir(parents=True, exist_ok=True, mode=0o700)
            self.ssh += ["-o", "ControlMaster=auto", "-o", f"ControlPath={control_dir}/%C", "-o", "ControlPersist=120"]

    def call(self, *args: str, stdin: dict | None = None) -> dict:
        cmd = [*self.ssh, self.target, f"{self.remote_cmd} {shlex.join(map(str, args))}"]
        try:
            p = subprocess.run(cmd, input=json.dumps(stdin) if stdin is not None else None, capture_output=True,
                               text=True, timeout=self.timeout_s)
        except subprocess.TimeoutExpired as e:
            raise PiError(f"{args[0]}: no answer in {self.timeout_s:.0f} s") from e
        try:
            out = json.loads(p.stdout)
        except ValueError:
            raise PiError(f"{args[0]}: exit {p.returncode}: {(p.stderr or p.stdout).strip()[-400:]}") from None
        if p.returncode or "error" in out:
            raise PiError(f"{args[0]}: {out.get('error') or p.stderr.strip()[-400:]}")
        return out

    def _rsync(self, args: list[str], files: list[str] | None = None) -> None:
        with tempfile.NamedTemporaryFile("w", suffix=".list", delete=False) as f:
            f.write("".join(f"{x}\n" for x in files or []))
        try:
            cmd = [self.rsync, "-a", "--timeout=60", "-e", shlex.join(self.ssh),
                   *([f"--files-from={f.name}"] if files is not None else []), *args]
            p = subprocess.run(cmd, capture_output=True, text=True, timeout=max(self.timeout_s, 1800))
            if p.returncode:
                raise PiError(f"rsync exit {p.returncode}: {(p.stderr or p.stdout).strip()[-400:]}")
        except subprocess.TimeoutExpired as e:
            raise PiError("rsync timed out") from e
        finally:
            os.unlink(f.name)

    def pull(self, root: str, files: list[str], dest: Path) -> None:
        """`files` (relative to `root` on the Pi) into `dest` under the same relative paths."""
        if files:
            Path(dest).mkdir(parents=True, exist_ok=True)
            self._rsync([f"{self.target}:{root.rstrip('/')}/", f"{dest}/"], files)

    def push(self, src: Path, files: list[str], root: str) -> None:
        """`files` (relative to `src` here) into `root` on the Pi under the same relative paths."""
        if files:
            self._rsync([f"{src}/", f"{self.target}:{root.rstrip('/')}/"], files)

    def pull_tree(self, src: str, dest: Path, exclude: list[str]) -> None:
        Path(dest).mkdir(parents=True, exist_ok=True)
        self._rsync([*(f"--exclude={x}" for x in exclude), f"{self.target}:{src.rstrip('/')}/", f"{dest}/"])


def git_commit(path: Path) -> str | None:
    """The checkout's commit, "<commit>-dirty" with local changes to tracked files (as deploy.sh's);
    None when it is not a git checkout."""
    try:
        p = subprocess.run(["git", "-C", str(path), "rev-parse", "HEAD"], capture_output=True, text=True, timeout=10)
        head = p.stdout.strip() if p.returncode == 0 else ""
        if not head:
            return None
        d = subprocess.run(["git", "-C", str(path), "status", "--porcelain", "--untracked-files=no"],
                           capture_output=True, text=True, timeout=30)
        return head + "-dirty" if d.returncode or d.stdout.strip() else head
    except (OSError, subprocess.SubprocessError):
        return None


same_commit = remote.same_commit


def packages() -> dict:
    """The versions of what the solve runs on here (recorded with each result on the Pi)."""
    out = {"python": sys.version.split()[0], "platform": sys.platform}
    for name in PACKAGES:
        try:
            out[name] = importlib.metadata.version(name)
        except importlib.metadata.PackageNotFoundError:
            pass
    try:
        import cv2                                    # however it was installed (a wheel's name, or not)
        out["cv2"] = cv2.__version__
    except Exception:
        pass
    return out


def check_masker(env: dict, cwd: Path = HERE) -> str | None:
    """Why the mask model does not load with `env` (BiRefNet: torch, transformers, its weights), or
    None. As run_hand.check_segmenter, in a process of its own."""
    try:
        done = subprocess.run([sys.executable, "-c", "from hand_study import segment; segment.masker()"], cwd=cwd,
                              env=env, capture_output=True, text=True, timeout=600)
    except subprocess.TimeoutExpired:
        return "the mask model did not load in 10 min"
    if done.returncode:
        last = (done.stderr.strip().splitlines() or [f"exit {done.returncode}"])[-1]
        return f"the mask model ({env.get('STUDY_SEGMENTER') or 'default'}) does not load here: {last[:200]}"
    return None


def worker_id(mirror: Path) -> str:
    """This mirror's own id (made once): two Macs with the same host name are two workers."""
    f = Path(mirror) / ".worker_id"
    try:
        return f.read_text().strip()
    except OSError:
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text(uuid.uuid4().hex[:6])
        return f.read_text().strip()


def lane_command(run: Path, sessions: list[Path]) -> list[str]:
    """A solve lane: the console's own worker, following the run, ending with this process."""
    return [sys.executable, "-m", "hand_study.worker", *map(str, sessions), "--follow", "--skip-errors",
            "--parent", str(os.getpid())]


class Worker:
    def __init__(self, pi: Pi, mirror: Path, name: str, lanes: int = 2, want: int | None = None,
                 experiment: Path = HERE, command=lane_command, code: str | None = None,
                 description: str | None = None, any_code: bool = False, any_description: bool = False,
                 masker=check_masker, min_free_gb: float = MIN_FREE_GB, code_of=None):
        self.pi, self.mirror, self.lanes = pi, Path(mirror).expanduser().absolute(), max(int(lanes), 1)
        self.name = remote._safe(name)           # as the Pi names its push folder
        self.want = want if want is not None else max(remote.WANT, 3 * self.lanes)
        self.experiment, self.command = Path(experiment), command
        self.code, self.description = code, description
        self.any_code, self.any_description = any_code, any_description
        self.masker, self.min_free_gb = masker, float(min_free_gb)
        self.code_of = code_of                                  # the checkout's commit now (git_commit), or None
        self.sick: dict[str, float] = {}                        # run -> when its solves last looked sick here
        self.procs: dict[str, list[subprocess.Popen]] = {}      # run (relative) -> its lanes
        self.started: dict[str, float] = {}                    # run -> when its lanes last started
        self.refused: dict[str, str] = {}                       # run -> another checkout's (check)
        self.failing: dict[str, tuple[str, float]] = {}         # run -> (why, until): lanes dying, masker, Pi refused
        self.deaths: dict[str, list[float]] = {}                # run -> when its lanes died
        self.masks: dict[str, tuple[str | None, float]] = {}    # solver settings -> (masker problem, when checked)
        self.overall: str | None = None                         # why nothing is solved here (disk, masker)
        self.forced: set[str] = set()                           # runs solved under --any-* (said once)
        self.pi_home: str | None = None
        self.mirror.mkdir(parents=True, exist_ok=True)
        # One worker per mirror: a second one would clear the first one's lane locks (recover).
        self._lock = open(self.mirror / ".worker.lock", "w")
        try:
            fcntl.flock(self._lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            self._lock.close()
            raise SystemExit(f"another orca-rig-worker uses {self.mirror}: stop it first (or give --mirror)")
        (self.mirror / "logs").mkdir(exist_ok=True)
        self.recover()

    @property
    def problems(self) -> dict[str, str]:
        """Run -> why it is not solved here now (another checkout, lanes dying, the masker, the Pi)."""
        now = time.time()
        for run, (why, until) in list(self.failing.items()):
            if until <= now:
                del self.failing[run]
                log(f"{Path(run).name}: tried again ({why})")
        return {**{k: why for k, (why, _) in self.failing.items()}, **self.refused}

    def fail(self, run: str, why: str, hold_s: float = HOLD_S) -> None:
        """Run `run` is not solved here for `hold_s`: the Pi is told (its leases go to another Mac)."""
        if run not in self.failing:
            log(f"NOT SOLVING {Path(run).name} for {hold_s / 60:.0f} min: {why}")
        self.failing[run] = (why, time.time() + hold_s)
        self.stop(run)

    # ---- local state -----------------------------------------------------------------------------
    def local(self, rel_path: str) -> Path:
        p = (self.mirror / rel_path).resolve()
        if not p.is_relative_to(self.mirror.resolve()):
            raise PiError(f"a path outside the mirror: {rel_path}")
        return p

    def recover(self) -> None:
        """At the start no lane runs: the locks a killed lane left are cleared, the staging emptied."""
        for lock in self.mirror.glob(f"rigs/*/runs/*/*/sessions/*/configs/*/{LOCK}"):
            lock.unlink(missing_ok=True)
        shutil.rmtree(self.mirror / ".staging", ignore_errors=True)

    def local_runs(self) -> list[Path]:
        return [r for r in sorted(self.mirror.glob("rigs/*/runs/*/*")) if (r / "run.yaml").exists()
                and not (remote.read_json(r / remote.RUN_STATE) or {}).get("archived")]

    @staticmethod
    def to_solve(run: Path) -> list[Path]:
        """The run's poses here with photos, not solved, in a session whose mount is known."""
        return [d for s in sorted(run.glob("sessions/*")) if (s / "plan.json").exists() and not remote.mount_pending(s)
                for d in sorted((s / "configs").glob("*")) if (d / "meta.json").exists() and not remote.solved(d)]

    @staticmethod
    def to_push(run: Path) -> list[Path]:
        """The run's poses solved here and not yet accepted by the Pi (a failed one only once it was
        tried RETRIES times again)."""
        return [d for d in sorted(run.glob("sessions/*/configs/*")) if remote.solved(d)
                and not (d / remote.ACCEPTED).exists() and not (d / LOCK).exists()
                and ((d / "est.json").exists() or len((remote.read_json(d / TRIES) or {}).get("errors") or []) >= RETRIES)]

    def set_aside(self, pose: Path, why: str) -> bool:
        """An older look of a pose (the Pi took it again): kept in the session's superseded/."""
        if (pose / LOCK).exists():
            return False
        old = (remote.pose_inputs(pose) or {}).get("digest", "none")[:8]
        dst = pose.parents[1] / "superseded" / f"{pose.name}-{old}"
        k = 1
        while dst.exists():
            k += 1
            dst = dst.with_name(f"{pose.name}-{old}-{k}")
        dst.parent.mkdir(parents=True, exist_ok=True)
        os.replace(pose, dst)
        log(f"{pose.name}: {why}: the earlier look kept in {dst.relative_to(self.mirror)}")
        return True

    # ---- one round -------------------------------------------------------------------------------
    def problem(self) -> str | None:
        return "; ".join(sorted({*self.problems.values(), *([self.overall] if self.overall else [])})) or None

    def solver(self) -> dict:
        """What solves here, sent with each result (the Pi checks it against the run and keeps it)."""
        return {remote.CODE_KEY: self.code, "orcahand_description": self.description, "worker": self.name,
                "host": socket.gethostname(), "any_code": self.any_code, "any_description": self.any_description,
                "packages": self.__dict__.setdefault("_packages", packages())}

    def recheck_code(self) -> None:
        """The checkout changed under the worker (a commit, an edit): the lanes load whatever is there
        when they start, so they are stopped and every run is checked against the new code."""
        if self.code_of is None:
            return
        now = self.code_of()
        if now != self.code:
            log(f"WARNING: this checkout changed ({str(self.code)[:12]} -> {str(now)[:12]}): the lanes stop, "
                "every run is checked against the new code")
            for name in list(self.procs):
                self.stop(name)
            self.code, self.forced = now, set()
            self.refused.clear()

    def preflight(self) -> str | None:
        """Why this Mac can solve nothing now (the mirror's disk, the mask model with the default
        settings: BiRefNet), or None. The masker is loaded once (again after PREFLIGHT_S when it failed)."""
        free = remote.free_gb(self.mirror)
        if free < self.min_free_gb:
            return f"only {free:.1f} GB free on this Mac (needs {self.min_free_gb:g} GB for the photos)"
        return self.masker_problem(DEFAULT_SOLVER_ENV)

    def masker_problem(self, solver_env: dict) -> str | None:
        key = json.dumps(solver_env, sort_keys=True)
        why, t = self.masks.get(key, (None, 0.0))
        if not t or why and time.time() - t >= PREFLIGHT_S:
            env = {k: v for k, v in os.environ.items() if k not in DROP_ENV and not k.startswith("STUDY_")}
            env.update({str(k): str(v) for k, v in solver_env.items()})
            env.update({"ORCA_HOME": str(self.mirror), "PYTHONPATH": os.pathsep.join(
                filter(None, [str(self.experiment), os.environ.get("PYTHONPATH")]))})
            why = self.masker(env) if self.masker else None
            self.masks[key] = (why, time.time())
            if why:
                log(f"PREFLIGHT: {why}")
        return why

    def poll(self) -> dict:
        """One round; what it did (for the log and the tests)."""
        did = {"pulled": 0, "pushed": {}, "archived": [], "lanes": 0}
        self.recheck_code()
        self.overall = self.preflight()
        problems = self.problems
        refuse = [remote.ALL] if self.overall else sorted(problems)
        try:
            j = self.pi.call("jobs", "--worker", self.name, "--want", str(0 if self.overall else self.want),
                             "--lanes", str(self.lanes),
                             "--host", socket.gethostname(), *(["--code", self.code] if self.code else []),
                             *(["--description", self.description] if self.description else []),
                             *(["--problem", self.problem()] if self.problem() else []),
                             *(["--any-code"] if self.any_code else []),
                             *(["--any-description"] if self.any_description else []),
                             *(x for run in refuse for x in ("--refuse", run)))
        except PiError as e:
            log(f"the Pi: {e}")
            did["lanes"] = self.tend_lanes(None)
            return {**did, "error": str(e)}
        self.pi_home = j["pi"]["home"]
        listed = {r["run"] for r in j.get("runs") or []}
        self.refused = {k: v for k, v in self.refused.items() if k in listed}   # a run gone: no longer refused
        self.failing = {k: v for k, v in self.failing.items() if k in listed}
        try:
            self.pi.pull(self.pi_home, sorted({f for files in (j.get("rigs") or {}).values() for f in files}),
                         self.mirror)
        except PiError as e:
            log(f"the rig's files: {e}")
        for r in j.get("runs") or []:
            try:
                did["pulled"] += self.take(r)
            except PiError as e:
                log(f"{r['run']}: {e}")
        for run in self.local_runs():
            self.retry_failed(run)
        did["lanes"] = self.tend_lanes(j)
        for run in self.local_runs():
            try:
                for k, v in self.push(run).items():
                    did["pushed"][k] = did["pushed"].get(k, 0) + v
            except PiError as e:
                log(f"{run.name}: push: {e}")
        for r in j.get("runs") or []:
            if r.get("archive"):
                try:
                    if self.archive(r):
                        did["archived"].append(r["run"])
                except PiError as e:
                    log(f"{r['run']}: archive: {e}")
        return did

    def check(self, r: dict) -> str | None:
        """Why run `r` is not solved here: another orcahand_description or rig code than this Mac's
        (unknown, or a checkout with local changes, counts as another)."""
        name = Path(r["run"]).name
        why = []
        if not same_commit(r.get("orcahand_description"), self.description):
            why.append(("any_description", f"run {name} was taken with orcahand_description "
                        f"{str(r.get('orcahand_description'))[:12]}, this Mac has {str(self.description)[:12]}"))
        if not same_commit(r.get(remote.CODE_KEY), self.code):
            why.append(("any_code", f"run {name} was taken with rig code {str(r.get(remote.CODE_KEY))[:12]}, "
                        f"this Mac has {str(self.code)[:12]}"))
        forced = [w for flag, w in why if getattr(self, flag)]
        if forced and r["run"] not in self.forced:
            self.forced.add(r["run"])
            log(f"WARNING: SOLVING ANYWAY ({' and '.join('--' + f.replace('_', '-') for f, w in why if w in forced)}): "
                f"{'; '.join(forced)}. Each result says so on the Pi (remote.json).")
        return next((w for flag, w in why if not getattr(self, flag)), None)

    def take(self, r: dict) -> int:
        """The run's small files into the mirror, then the poses leased to this worker not here yet:
        staged, checked file by file against their sha256, moved into place. How many came. A run
        the Pi lists again after this Mac archived it (resumed, or its failed poses retried) is taken
        up again; a pose it leases that this Mac had sent (its result is not there now) is sent or
        solved again."""
        why = self.check(r)
        if why:
            if self.refused.get(r["run"]) != why:
                log(f"NOT SOLVED HERE: {why} (start the worker from a clean checkout at the run's commit, or "
                    "--any-code / --any-description)")
            self.refused[r["run"]] = why
            return 0
        self.refused.pop(r["run"], None)
        if r["run"] in self.failing:
            return 0
        if r.get("poses") and (why := self.masker_problem(r.get(remote.SOLVER_ENV_KEY) or {})):
            self.fail(r["run"], why, PREFLIGHT_S)
            return 0
        run = self.local(r["run"])
        state = remote.read_json(run / remote.RUN_STATE) or {}
        if state.get("archived"):                  # the Pi lists it: not archived there now
            state.setdefault("archived_before", []).append(state.pop("archived"))
            remote.write_json(run / remote.RUN_STATE, state)
            log(f"{run.name}: listed by the Pi again (resumed, or retried): taken up again")
        self.pi.pull(f"{self.pi_home}/{r['run']}", r["files"], run)
        want = []
        for p in r.get("poses") or []:
            here = self.local(p["pose"])
            if here.exists():
                have = remote.pose_inputs(here)
                if have and have["digest"] == p["digest"]:
                    self.again(here)
                    continue
                if not self.set_aside(here, "taken again on the Pi"):
                    continue                                    # a lane is solving the old look: next round
            want.append(p)
        if not want:
            return 0
        staging = self.mirror / ".staging"
        shutil.rmtree(staging, ignore_errors=True)
        self.pi.pull(self.pi_home, [f"{p['pose']}/{n}" for p in want for n in p["files"]], staging)
        n = 0
        for p in want:
            got = staging / p["pose"]
            bad = [f for f, (size, h) in p["files"].items()
                   if not (got / f).is_file() or (got / f).stat().st_size != size or remote.sha256(got / f) != h]
            if bad or set(remote.input_names(got)) != set(p["files"]):
                log(f"{p['pose']}: not as listed ({', '.join(bad) or 'other files'}): pulled again next round")
                continue
            here = self.local(p["pose"])
            here.parent.mkdir(parents=True, exist_ok=True)
            os.replace(got, here)
            remote.pose_inputs(here)                            # its inputs.json: the digest it is solved on
            n += 1
        shutil.rmtree(staging, ignore_errors=True)
        if n:
            log(f"{Path(r['run']).name}: {n} pose{'s' * (n != 1)} pulled")
        return n

    def again(self, pose: Path) -> None:
        """A pose the Pi leases although this Mac sent its result (the Pi's `retry`, or the result
        lost): a result is sent again, a failed one solved again from the start."""
        if not (pose / remote.ACCEPTED).exists() or (pose / LOCK).exists():
            return
        t = int(time.time())
        os.replace(pose / remote.ACCEPTED, pose / f"{remote.ACCEPTED}.sent-{t}")
        if (pose / remote.ERROR).exists() and not (pose / "est.json").exists():
            os.replace(pose / remote.ERROR, pose / f"{remote.ERROR}.sent-{t}")
            (pose / TRIES).unlink(missing_ok=True)
            log(f"{pose.name}: the Pi asks for it again: solved again")

    def retry_failed(self, run: Path) -> None:
        """A pose whose solve failed here, not sent yet: solved again (its error kept in TRIES) up to
        RETRIES times, RETRY_WAIT_S after each failure, then its error is sent. SICK_N poses failing
        alike within SICK_S: this Mac looks sick for the run (memory, the GPU after a sleep), so it
        stops solving it for HOLD_S and keeps their errors meanwhile (fail)."""
        now, alike = time.time(), {}
        for d in sorted(run.glob("sessions/*/configs/*")):
            if not (d / remote.ERROR).exists() or (d / "est.json").exists() or (d / remote.ACCEPTED).exists() \
                    or (d / LOCK).exists():
                continue
            tries = remote.read_json(d / TRIES) or {"errors": []}
            last = ((d / remote.ERROR).read_text(errors="replace").strip().splitlines() or ["?"])[-1][:300]
            failed_at = (d / remote.ERROR).stat().st_mtime
            if now - failed_at < SICK_S:
                alike.setdefault(last, set()).add(d.name)
            if len(tries["errors"]) >= RETRIES:
                continue
            if now - failed_at < RETRY_WAIT_S[min(len(tries["errors"]), len(RETRY_WAIT_S) - 1)]:
                continue
            tries["errors"].append({"t": time.time(), "error": last})
            remote.write_json(d / TRIES, tries)
            (d / remote.ERROR).unlink()
            log(f"{d.name}: its solve failed ({last[:120]}): solving it again "
                f"({len(tries['errors'])}/{RETRIES})")
        name = self.rel(run)
        sick = next((line for line, poses in alike.items() if len(poses) >= SICK_N), None)
        if sick and name not in self.failing and now - self.sick.get(name, 0.0) >= SICK_EVERY_S:
            self.sick[name] = now
            self.fail(name, f"its solves keep failing here alike ({sick[:160]}): this Mac may be short of "
                            f"memory or its GPU stuck; its errors are kept here meanwhile")

    def lane_env(self, run: Path) -> dict:
        info = remote.read_yaml(run / "run.yaml") or {}
        env = {k: v for k, v in os.environ.items() if k not in DROP_ENV and not k.startswith("STUDY_")}
        env.update({str(k): str(v) for k, v in (info.get(remote.SOLVER_ENV_KEY) or {}).items()})
        env.update({"STUDY_RUN": str(run), "STUDY_ROM_CONFIG": str(run / "bench" / str(info.get("model")) / "config.yaml"),
                    "ORCA_HOME": str(self.mirror), "PYTHONUNBUFFERED": "1",
                    "PYTHONPATH": os.pathsep.join(filter(None, [str(self.experiment), os.environ.get("PYTHONPATH")]))})
        return env

    def tend_lanes(self, j: dict | None) -> int:
        """Lanes for the runs with poses to solve here: `lanes` for the first (one with a baseline to
        solve first, else the oldest), one more for another run's baseline (the Pi's night waits on it);
        a run's lanes stop once it has nothing left here and the Pi has ended it or no longer lists it
        (or it cannot be solved here). How many lanes run."""
        listed = {r["run"]: r for r in (j or {}).get("runs") or []}
        problems = self.problems
        for name, procs in list(self.procs.items()):
            run = self.local(name)
            alive = [p for p in procs if p.poll() is None]
            for p in procs:
                if p.poll() is not None and p.returncode not in (0, -signal.SIGTERM) and not getattr(p, "_said", False):
                    p._said = True
                    log(f"{run.name}: a solve lane died (exit {p.returncode}): see {self.mirror / 'logs'}")
                    now = time.time()
                    deaths = [t for t in self.deaths.get(name, []) if now - t < DEATHS_S] + [now]
                    self.deaths[name] = deaths
                    if len(deaths) >= LANE_DEATHS:
                        self.deaths[name] = []
                        self.fail(name, f"its solve lanes died {len(deaths)} times (last exit {p.returncode}; "
                                        f"the log: {self.mirror / 'logs'})")
                        problems = self.problems
            gone = j is not None and (name not in listed or listed[name].get("ended")) and not self.to_solve(run)
            if name in self.procs and (gone or name in problems or self.overall or not alive):
                self.stop(name)
        if self.overall:
            return 0
        work = [r for r in self.local_runs() if self.to_solve(r) and self.rel(r) not in problems]
        work.sort(key=lambda r: (not any(remote.is_baseline(p.parents[1]) for p in self.to_solve(r)),
                                 str((remote.read_yaml(r / "run.yaml") or {}).get("started"))))
        for k, run in enumerate(work):
            name = self.rel(run)
            if name in self.procs:
                continue
            baseline = any(remote.is_baseline(p.parents[1]) for p in self.to_solve(run))
            n = self.lanes if k == 0 and not any(self.procs.values()) else 1 if baseline else 0
            if not n or time.time() - self.started.get(name, 0.0) < RESTART_S:
                continue
            self.start(run, n)
        return sum(1 for ps in self.procs.values() for p in ps if p.poll() is None)

    def rel(self, run: Path) -> str:
        return Path(run).relative_to(self.mirror).as_posix()

    def start(self, run: Path, n: int) -> None:
        sessions = sorted((s for s in run.glob("sessions/*") if (s / "plan.json").exists()),
                          key=lambda s: (not remote.is_baseline(s), s.name))     # the baseline first
        name = self.rel(run)
        tag = (remote.read_yaml(run / "run.yaml") or {}).get("tag") or run.name
        env = self.lane_env(run)
        procs = []
        for k in range(n):
            out = (self.mirror / "logs" / f"{tag}-lane{k}.log").open("a")
            procs.append(subprocess.Popen(self.command(run, sessions), cwd=self.experiment, env=env, stdout=out,
                                          stderr=subprocess.STDOUT, start_new_session=True))
            out.close()
        self.procs[name], self.started[name] = procs, time.time()
        log(f"{run.name}: {n} solve lane{'s' * (n != 1)} started")

    def stop(self, name: str) -> None:
        for p in self.procs.pop(name, []):
            if p.poll() is None:
                try:
                    os.killpg(p.pid, signal.SIGTERM)
                except OSError:
                    pass
                try:
                    p.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(p.pid, signal.SIGKILL)
                    p.wait()
        for lock in self.local(name).glob(f"sessions/*/configs/*/{LOCK}"):
            lock.unlink(missing_ok=True)       # a lane stopped mid-solve: its pose is solved again

    def close(self) -> None:
        for name in list(self.procs):
            self.stop(name)
        self._lock.close()

    def push(self, run: Path) -> dict:
        """Every pose of `run` solved here and not accepted yet: pushed, then `accept`ed. Counts per state."""
        poses = self.to_push(run)
        if self.rel(run) in self.failing:            # sick here (retry_failed): its errors are not final
            poses = [d for d in poses if (d / "est.json").exists()]
        if not poses or self.pi_home is None:
            return {}
        items, files = [], []
        for d in poses:
            names = ([n for n in remote.RESULTS if (d / n).is_file()] if (d / "est.json").is_file()
                     else [remote.ERROR])                   # a solve that failed: its error, once
            inputs = remote.pose_inputs(d)
            if inputs is None:
                continue
            rel_pose = d.relative_to(self.mirror).as_posix()
            items.append({"pose": rel_pose, "inputs": inputs["digest"],
                          "files": {n: remote.sha256(d / n) for n in names}})
            files += [f"{rel_pose}/{n}" for n in names]
        self.pi.push(self.mirror, files, f"{self.pi_home}/{remote.STATE_DIR}/incoming/{self.name}")
        res = self.pi.call("accept", "--worker", self.name, stdin={"results": items, "solver": self.solver()})["results"]
        out: dict = {}
        for it in res:
            d = self.local(it["pose"])
            out[it["state"]] = out.get(it["state"], 0) + 1
            if it["state"] in ("accepted", "duplicate", "refused"):
                remote.write_json(d / remote.ACCEPTED, {"worker": self.name, "t": time.time(), "state": it["state"],
                                                        **({"why": it["why"]} if it.get("why") else {})})
            elif it["state"] == "stale":
                self.set_aside(d, "the Pi has newer photos of it")
            if it["state"] == "refused":           # not leased again while refused: the Pi would hand it back
                self.fail(self.rel(run), f"the Pi refused its results: {it.get('why')}")
            if it["state"] not in ("accepted", "duplicate"):
                log(f"{it['pose']}: {it['state']}" + (f" ({it['why']})" if it.get("why") else ""))
        if out:
            log(f"{run.name}: pushed {', '.join(f'{v} {k}' for k, v in sorted(out.items()))}")
        return out

    def archive(self, r: dict) -> bool:
        """A settled run: pulled whole, photos included (rsync takes only what is not here yet: the
        poses another Mac solved, a mount stop's unsolved poses, the earlier looks of poses taken
        again), then the Pi told which folders' photos this Mac holds (their inputs digest as read
        here): it deletes exactly those. Whether it was told."""
        if r["run"] in self.problems or self.overall:      # not with the disk short: it holds every photo
            return False
        run = self.local(r["run"])
        if self.to_push(run) or any((d / LOCK).exists() for d in run.glob("sessions/*/configs/*")):
            return False
        self.pi.pull_tree(f"{self.pi_home}/{r['run']}", run, exclude=[])
        holding = {}
        for d in remote.photo_folders(run):
            have = remote.pose_inputs(d, cache=False)
            if have:
                holding[d.relative_to(run).as_posix()] = have["digest"]
        res = self.pi.call("archived", "--worker", self.name, "--run", r["run"], stdin={"holding": holding})
        cleanup = res.get("cleanup") or {}
        remote.write_json(run / remote.RUN_STATE, {"archived": {"worker": self.name, "t": time.time()},
                                                   "pi_cleanup": cleanup})
        self.stop(r["run"])
        log(f"{run.name}: archived here ({run}); the Pi deleted {cleanup.get('deleted', 0)} photos"
            + (f", kept {len(cleanup['kept'])} folders it could not match" if cleanup.get("kept") else ""))
        return True

    def forever(self, poll_s: float = POLL_S) -> None:
        while True:
            t0 = time.time()
            try:
                self.poll()
            except Exception as e:                       # never dies on one bad round: logged, next round
                log(f"round failed: {type(e).__name__}: {e}")
            time.sleep(max(1.0, poll_s - (time.time() - t0)))


def description_commit() -> str | None:
    try:
        from visual_calibration.hand_model import description_commit as commit
        return commit()
    except Exception:
        return None


# The Mac held awake while the worker runs: no idle sleep (-i), no disk idle sleep (-m), no system sleep
# on AC power (-s: macOS honours it on AC only); the display may sleep. caffeinate -w ends with this
# process, however it ends. A caffeinate the worker was started under is left as it is: assertions add up.
# Closing the lid sleeps a Mac whatever its assertions, on AC power too, unless it is in closed-display
# mode (an external display, a keyboard or mouse and the power adapter connected).
CAFFEINATE_FLAGS = "-ims"
POWER_CHECK_S = 300.0           # how often the power source is looked at again (a warning when it changes)


def keep_awake(platform: str | None = None, which=shutil.which, popen=subprocess.Popen,
               pid: int | None = None) -> subprocess.Popen | None:
    """macOS: hold the Mac awake while this worker runs (caffeinate CAFFEINATE_FLAGS -w <this pid>),
    said once; elsewhere nothing. Returns caffeinate's process, None when none was started."""
    if (platform or sys.platform) != "darwin":
        return None
    exe = which("caffeinate")
    if not exe:
        log("WARNING: no caffeinate on this Mac: it may sleep while the worker runs")
        return None
    pid = pid or os.getpid()
    try:
        proc = popen([exe, CAFFEINATE_FLAGS, "-w", str(pid)], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except OSError as e:                         # never the worker's end: it runs, said to be unheld
        log(f"WARNING: caffeinate did not start ({e}): this Mac may sleep while the worker runs")
        return None
    log(f"holding this Mac awake while the worker runs (caffeinate {CAFFEINATE_FLAGS} -w {pid}): no idle or system "
        "sleep on AC power, the display may sleep; closing the lid still sleeps it (unless an external display is "
        "connected)")
    return proc


def power_source(run=subprocess.run) -> str | None:
    """"AC Power", "Battery Power" or "UPS Power" as `pmset -g batt` says this Mac draws from; None when
    it cannot tell."""
    try:
        out = run(["pmset", "-g", "batt"], capture_output=True, text=True, timeout=10).stdout or ""
    except (OSError, subprocess.SubprocessError):
        return None
    for line in out.splitlines():
        if "drawing from" in line and "'" in line:
            return line.split("'")[1]
    return None


def power_warning(source: str | None) -> str | None:
    """What the worker says of the power source: on battery, that the Mac can sleep under it."""
    if source == "Battery Power":
        return ("WARNING: this Mac runs on battery: it may sleep anyway (the system-sleep hold works on AC power "
                "only, and a closed lid sleeps it): plug in the power adapter and keep the lid open")
    return None


def watch_power(platform: str | None = None, source=power_source, every_s: float = POWER_CHECK_S,
                sleep=time.sleep, rounds: int | None = None) -> None:
    """macOS: say at once when the Mac runs on battery, and again whenever the power source changes
    (to battery: the warning; back to AC: that it is). `rounds`: stop after that many looks (tests)."""
    if (platform or sys.platform) != "darwin":
        return
    last, n = None, 0
    while rounds is None or n < rounds:
        now = source()
        if now is not None and now != last:
            if power_warning(now):
                log(power_warning(now))
            elif last is not None:
                log(f"this Mac runs on {now} again")
            last = now
        n += 1
        if rounds is None or n < rounds:
            sleep(every_s)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(prog="orca-rig-worker", description=__doc__.split("\n\n")[0])
    p.add_argument("--pi", required=True, help="the Pi's host name (orca-pi.local) or user@host")
    p.add_argument("--user", default="orca", help="the Pi's user (default orca) when --pi has none")
    p.add_argument("--ssh", default=os.environ.get("ORCA_RIG_SSH", "ssh"),
                   help="the ssh command, e.g. 'ssh -i ~/.ssh/id_ed25519' (default: ssh, your own key)")
    p.add_argument("--remote-cmd", default=REMOTE_CMD, help=f"the Pi's CLI (default {REMOTE_CMD})")
    p.add_argument("--lanes", type=int, default=int(os.environ.get("ORCA_RIG_LANES") or 2),
                   help="solve processes (default 2; ~4-6 GB of memory each)")
    p.add_argument("--mirror", type=Path, help="where the runs are kept here (default ~/orca_rig_worker/<pi host>)")
    p.add_argument("--name", help="this worker's name on the Pi (default: the host name and the mirror's id)")
    p.add_argument("--min-free-gb", type=float, default=MIN_FREE_GB,
                   help=f"no poses taken with less free on this Mac (default {MIN_FREE_GB:g})")
    p.add_argument("--once", action="store_true", help="one round, then exit (the lanes are stopped)")
    p.add_argument("--any-code", action="store_true",
                   help="solve runs taken with other rig code than this checkout (or from a checkout with local "
                        "changes): logged, and recorded with each result on the Pi")
    p.add_argument("--any-description", action="store_true",
                   help="solve runs taken with another orcahand_description commit than this Mac's (recorded too)")
    p.add_argument("--poll", type=float, default=POLL_S)
    a = p.parse_args(argv)
    target = a.pi if "@" in a.pi else f"{a.user}@{a.pi}"
    mirror = a.mirror or Path.home() / "orca_rig_worker" / a.pi.split("@")[-1]
    name = a.name or f"{socket.gethostname().split('.')[0]}-{worker_id(mirror.expanduser())}"
    worker = Worker(Pi(target, a.ssh, a.remote_cmd, control_dir=Path.home() / ".ssh" / "orca-rig"), mirror, name,
                    a.lanes, code=git_commit(HERE), description=description_commit(), any_code=a.any_code,
                    any_description=a.any_description, min_free_gb=a.min_free_gb, code_of=lambda: git_commit(HERE))
    log(f"worker {name}: {target}, {a.lanes} lanes, mirror {worker.mirror}, code {str(worker.code)[:12]}, "
        f"orcahand_description {str(worker.description)[:12]}")
    if "dirty" in str(worker.code):
        log("WARNING: this checkout has local changes: runs are not solved here unless --any-code")
    for flag, what in (("any_code", "rig code"), ("any_description", "orcahand_description")):
        if getattr(a, flag):
            log(f"WARNING: --{flag.replace('_', '-')}: runs taken with another {what} are solved here; "
                "every result says so on the Pi")
    if not a.once:                               # held from before the preflight's model load on
        keep_awake()
        if sys.platform == "darwin":
            import threading
            threading.Thread(target=watch_power, daemon=True, name="power-watch").start()
    log(f"checking that this Mac can solve (the mask model loads, {a.min_free_gb:g} GB free) ...")
    log(f"preflight: {worker.preflight() or 'ok'}")

    def bye(*_):
        worker.close()
        sys.exit(0)
    signal.signal(signal.SIGTERM, bye)
    signal.signal(signal.SIGINT, bye)
    if a.once:
        log(json.dumps(worker.poll()))
        worker.close()
        return 0
    worker.forever(a.poll)
    return 0


if __name__ == "__main__":
    sys.exit(main())
