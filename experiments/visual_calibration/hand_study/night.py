"""The overnight runner: the steps of night/<tag>.json in order, resumable
(state in night/<tag>.state.json; a finished step is skipped, a collection resumes at its
first pose without photos). Safety: the hand and the plate never move together, torque off
after every block and on any error; an Abort (e-stop, motor error, > 65 °C, disk) ends the
night, other errors are retried (3x, 60 s apart). It keeps a heartbeat file (night/<tag>.heartbeat).

    python -m hand_study.night TAG [--hours 8] [--dry]
"""

from __future__ import annotations

import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import time
import traceback
from pathlib import Path

from hand_study import collect, hw, wear
from hand_study.configs import JOINTS, ROM

# What a baseline over its side's limit most likely is (Night.mount).
MOUNT_HINT = {"right": "is the hand mounted the right way round (a right hand: thumb and index side toward camera A, "
                       "the little finger away; turned 180° it fits at ~9.5-11 px)?",
              "left": "is the hand mounted the right way round (a left hand: little-finger side toward camera A, the "
                      "thumb away; turned 180° it fits at ~10-10.5 px)?"}


def ROM_OF(j: str) -> tuple[float, float]:
    import yaml
    try:
        return tuple(map(float, yaml.safe_load(BENCH.joinpath("config.yaml").read_text())["joint_roms"][j]))
    except Exception:
        return tuple(map(float, ROM[j]))


def collect_joints() -> list[str]:
    return list(JOINTS)


def projected_gb(spec: dict) -> float:
    """What the night writes: 4K JPEG q95 photos (~0.7 MB), slack films (960 px, ~1.5k frames a check),
    full-rate telemetry (~25 MB/h), masks and fits (~0.3 MB a pose)."""
    poses = sum(int(s.get("poses") or 0) for s in spec["steps"] if s["kind"] in ("collect", "adaptive", "free"))
    poses += sum(int(s.get("poses") or 0) // 3 for s in spec["steps"] if s["kind"] == "collision")
    views = 5.3
    slack = sum(s["kind"] == "slack" for s in spec["steps"])
    return poses * views * 0.7e-3 + poses * 0.3e-3 + slack * 1500 * 45e-6 + spec.get("hours", 8) * 0.025 + 0.2
from hand_study.hw import TT, Abort, FaultLog, Hand, MotorFault, Stream, Turntable, Wrapped, beat, call, recover
from hand_study import paths, remote
from hand_study.paths import STUDY, UI_STATE

TT_STATE = TT

NIGHT = STUDY / "night"
BENCH = Path.home() / "orca_bench/orcahand-touch-right"   # a night spec names its own (bench)
RETRIES = 3
CALIBRATE_LIMIT_S = 2400.0   # a confirmed calibration: up to 3 attempts (and the wrist in each when forced)
WORKERS = 5
MOUNT_WAIT_S = 1800.0        # the baseline's solve waited for at most this long (solved on this computer)
MOUNT_DEFER_S = 300.0        # solved by a Mac (hand_study.remote): this long, then the run goes on taking
                             # photos and checks the mount once a Mac has solved the baseline (deferred_mount)
REMOTE_LOG_S = 600.0         # a night waiting for a Mac says so in its log this often
REMOTE_HOLD_S = 600.0        # a remote run that waited this long for a Mac moves nothing until the operator's
                             # Continue on the console (they may have left the rig: operator_continue)
BUS_LOOK_S = 2.0             # the end pose after a Stop watches orca-ui's log this long for bus errors


class MountStop(Abort):
    """The baseline pose's fit stopped the run at the mount gate (Night.mount): its rms over the
    side's limit (``rms_gate``) or the masks suspect (``mount_suspect``). Never retried, a resilient
    night included: the same hand on the same plate fits the same. Its text is the operator's, with
    no Python repr (the night saves it as it is, and the facts as the state's ``mount_stop``)."""

    def __init__(self, record: dict):
        self.record = record
        super().__init__(mount_stop_text(record))


def mount_stop_text(record: dict) -> str:
    """What the operator reads after a mount stop (mount_<tag>.json's record). "Turn it 180°" only for
    a measurement whose fit is over the limit (every wrong mount measured fits at 8.9-11.4 px): a fit
    under it with masks that did not match is a hand the right way round with a mask problem, and a
    check stops after its measurement passed the same gate with the same mount minutes earlier."""
    fit = f"fit {record['rms_px']:.1f} px, limit {record['baseline_max_px']:g} px"
    if record.get("run_kind") == "check":
        return (f"The check stopped at the mount step ({fit}), but the measurement passed it minutes earlier: "
                "don't turn the hand, tell Diego.")
    if "rms_gate" in record["stopped_by"]:
        return (f"The hand looks mounted the wrong way round ({fit}). Turn it 180° on the plate and press "
                "Start again. If it already faces the right way, tell Diego.")
    return (f"The masks did not match the hand although the fit looks right ({fit}): don't turn the hand. "
            "Check the light and the background, then press Start again; if it stops again, tell Diego.")


def retakes_of(session: Path, pose: str) -> list[Path]:
    """The earlier looks of `pose` kept in retakes/ for a solve (<pose>-<number>; a recheck's are not)."""
    pat = re.compile(re.escape(pose) + r"-\d+")
    return sorted(d for d in (session / "retakes").glob(f"{pose}-*") if pat.fullmatch(d.name))


def connected_port(status: dict) -> str | None:
    """The port the hand's motors answer on, from orca-ui's /status: its motor port, else the board
    pinned (none while the console takes the one hand board on the machine)."""
    return (status.get("ports") or {}).get("motor") or status.get("board_pinned")


class Night:
    remote = False                   # a run whose poses a Mac solves (set from its run.yaml in __init__)
    _remote_said = 0.0
    need_continue = 0.0              # a remote wait this long (s) is not answered yet: nothing moves before

    def __init__(self, tag: str, hours: float):
        self.tag = tag
        self.spec = json.loads((NIGHT / f"{tag}.json").read_text())
        self.state_path = NIGHT / f"{tag}.state.json"
        self.log_path = NIGHT / f"{tag}.log"
        self.state = json.loads(self.state_path.read_text()) if self.state_path.exists() else \
            {"tag": tag, "started": time.time(), "done": {}, "errors": []}
        self.state.pop("cut_short", None)            # a resumed night is not cut short (yet)
        self.state.pop("torque_off", None)           # nor latched: resuming is the operator's own start
        self.state.pop("end_stage", None)            # nor ended in a pose
        hw.TORQUE_LATCH[0] = None
        hw.HAND_SUSPECT[0] = self.state.get("hand_suspect")   # a motor problem earlier in the run stays one
        hw.ON_SUSPECT[0] = lambda: self.save(hand_suspect=hw.HAND_SUSPECT[0])   # on file at once
        self.deadline = self.state.setdefault("deadline", self.state["started"] + hours * 3600)
        # The hand's progress pose while the run waits on the computer (progress_pose): the stage
        # shown, whether the hand still holds it, the poses left to solve when the photos were done.
        self.pose_stage, self.pose_held, self.unsolved_at_start, self._free = "open", True, None, None
        # A run whose poses a Mac solves (run.yaml solve: remote): its waits for the solves have no
        # time limit, do not count against its deadline, and its mount may be checked later.
        self.remote = remote.is_remote(STUDY)
        self._remote_said = 0.0
        global BENCH
        BENCH = Path(self.spec.get("bench") or BENCH).expanduser()
        hw.MOTORS = self.spec.get("motors", hw.MOTORS)
        from hand_study import hardstops
        hardstops.RMS_MAX_PX = float(self.spec.get("rms_max_px", hardstops.RMS_MAX_PX))
        hw.TRACK_MA = float(self.spec.get("track_ma", hw.TRACK_MA))
        hw.RESILIENT = bool(self.spec.get("resilient"))
        hw.HEARTBEAT = NIGHT / f"{tag}.heartbeat"
        hw.FAULTS = FaultLog(NIGHT / f"{tag}-faults.jsonl")
        hw.PLATE_MISSES.clear()
        # The console's hand run has an operator: a plate that cannot reach a target pauses for them.
        hw.PAUSE = (hw.Pause(NIGHT, tag, on_end=self.plate_paused, on_start=self.plate_paused)
                    if os.environ.get(paths.CONSOLE_ENV) else None)

    PAUSE_KEYS = ("id", "target", "at", "tries", "since", "ended", "paused_s", "how", "let_go")

    def plate_paused(self, ev: dict) -> None:
        """A stuck plate's pause began (how "paused": a Stop or E-STOP kills the run before its end) or
        ended (hw.Turntable.ask_operator): kept in the state (`plate_pauses`, the run's summary); an
        ended one moves the deadline later by its length (the operator's time is not the run's)."""
        pauses = self.state.setdefault("plate_pauses", [])
        rec = {k: ev.get(k) for k in self.PAUSE_KEYS}
        if "how" not in ev:
            rec["how"] = "paused"
        same = [i for i, p in enumerate(pauses) if p.get("id") is not None and p.get("id") == ev.get("id")]
        if same:
            pauses[same[0]] = rec
        else:
            pauses.append(rec)
        if "how" in ev:
            self.deadline += float(ev.get("paused_s") or 0.0)
        self.save(deadline=self.deadline)

    NOTE_ON = ("MOTOR FAULT", "HOT at", "WRAP", "cooled to", "cooling:", "turntable to", "turntable re-homed",
               "turntable reconnect", "restarting orca-ui", "orca-ui back", "own stops from", "mount ", "recalibrating after",
               "deadline reached", "night done", "ABORTED", "preflight:")

    def log(self, msg: str) -> None:
        line = f"{time.strftime('%H:%M:%S')} {msg}"
        print(line, flush=True)
        with self.log_path.open("a") as f:
            f.write(line + "\n")
        if msg.startswith(self.NOTE_ON) or (msg.startswith("motors ") and " back" in msg):
            self.note(msg.split("\n")[0])

    def note(self, text: str) -> None:
        """One line to orca-ui's study feed (the Study tab), as "runner"; never blocks or fails the night."""
        import threading
        import urllib.request
        if self.spec.get("mode") != "protocol" or os.environ.get("STUDY_NO_NOTES"):
            return
        url = hw.UI + f"/visual-calibration/study/notes/{self.tag}"
        body = json.dumps({"who": "runner", "text": text[:240]}).encode()

        def post():
            try:
                urllib.request.urlopen(urllib.request.Request(url, data=body, headers={"Content-Type": "application/json"},
                                                              method="POST"), timeout=5).read()
            except Exception:
                pass
        threading.Thread(target=post, daemon=True).start()

    def step_line(self, st: dict) -> str:
        what = f"{st['name']} ({st.get('label') or st['kind']})"
        if st.get("session"):
            c = Path(st["session"]) / "configs"
            return f"{what}: {len(list(c.glob('*/meta.json')))}/{st.get('poses')} poses"
        return what

    def save(self, **kv) -> None:
        if hw.HAND_SUSPECT[0] and not self.state.get("hand_suspect"):
            kv.setdefault("hand_suspect", hw.HAND_SUSPECT[0])     # kept for the end pose after a Stop
        self.state.update(kv, t=time.time())
        tmp = self.state_path.with_suffix(".tmp")
        tmp.write_text(json.dumps(self.state, indent=1))
        tmp.replace(self.state_path)

    def reconnect_plate(self) -> None:
        """A wedged turntable port ('Port is in use') clears with a release and a new connection."""
        try:
            call("/visual-calibration/turntable/release", {}, timeout=20)
            time.sleep(1)
            st = call("/visual-calibration/turntable/connect", {}, timeout=30)
            self.log(f"turntable reconnected at {st.get('angle')}")
            if self.spec.get("resilient"):
                call("/torque/disable", {}, timeout=20)          # the hand still while the plate homes
                st = call("/visual-calibration/turntable/home", {}, timeout=120)
                call("/visual-calibration/turntable/torque-off", {}, timeout=20)
                self.log(f"turntable re-homed: {st.get('angle')}")
        except Exception as e:
            self.log(f"turntable reconnect failed: {e}")

    def connected(self, wait_s: float = 10.0) -> bool:
        t0 = time.time()
        while True:
            try:
                if call("/status", timeout=5).get("state") == "connected":
                    return True
            except Exception:
                pass
            if time.time() - t0 > wait_s:
                return False
            beat("waiting for the hand")
            time.sleep(3)

    def board_of_hand(self) -> str | None:
        """The hand's motor port now (it may have re-enumerated, e.g. usbmodem1101 -> 1103)."""
        try:
            bs = [b for b in call("/boards", timeout=60)["boards"] if b.get("hand_id") == self.spec["hand"] and b.get("role") != "rig"]
        except Exception:
            return None
        return bs[0]["device"] if bs else None

    def unstick_bus(self) -> None:
        """'Port is in use' / failing sync reads for > hw.BUS_STUCK_S: reconnect the hand; still
        stuck 15 s later, restart orca-ui (one instance, on the hand's current port)."""
        self.log("bus stuck: reconnecting the hand")
        try:
            call("/reconnect", {}, timeout=30)
        except Exception as x:
            self.log(f"bus reconnect: {x}")
        self.connected(60)
        for _ in range(15):
            beat("bus check")
            time.sleep(1)
        if hw.BUS_STUCK[0] and time.time() - hw.BUS_STUCK[0] > hw.BUS_STUCK_S:
            self.log("bus still stuck after the reconnect: restarting orca-ui")
            self.ui_restart(board=self.board_of_hand())
            hw.BUS_STUCK[0] = 0.0

    def ladder(self, e: BaseException, st: dict, attempt: int) -> None:
        """Clemens' escalation ladder for any fault: cool, clear/reboot, re-read (recalibrate on a lost
        turn), reconnect the board (or its new port), restart orca-ui, re-home the plate, check the
        mount; the step then resumes at its first unfinished pose. Only hw.Safety ends the night."""
        self.note(f"fault in {st['name']}: {str(e)[:150]}; recovering (attempt {attempt + 1})")
        self.safe_off()
        steps = []
        try:                                                        # 1 torque off, cool
            h = Hand(self.stream)
            if h.hottest() >= hw.PAUSE_TEMP_C:
                h.cool_if_hot(self.log, cool_to=hw.COOL_TO_C, max_wait_s=3600)
                h.torque(False)
                steps.append("cooled")
        except hw.Safety:
            raise
        except Exception as x:
            self.log(f"ladder 1 (cool): {x}")
        try:                                                        # 2 clear errors / reboot, 3 lost turn
            h = Hand(self.stream)
            bad = [Hand._fault_info(x) for x in h.motors()["motors"] if x["hw_error"] and x["joint"] not in hw.DEAD]
            if bad:
                recover(h, MotorFault("hardware error", bad), st["name"], self.log)
                steps.append("rebooted")
        except Wrapped:
            self.rewrap(st)
            steps.append("recalibrated (lost turn)")
        except hw.Safety:
            raise
        except Exception as x:
            self.log(f"ladder 2 (reboot): {x}")
        if isinstance(e, hw.BusStuck) or (hw.BUS_STUCK[0] and time.time() - hw.BUS_STUCK[0] > hw.BUS_STUCK_S):
            self.unstick_bus()                                      # 4a a stuck bus: reconnect, else restart orca-ui
            steps.append("bus unstuck")
            self.stream.close()
            self.stream = Stream()
        if not self.connected():                                    # 4 the board
            try:
                call("/reconnect", {}, timeout=30)
            except Exception as x:
                self.log(f"ladder 4 (reconnect): {x}")
            ok = self.connected(90)
            if not ok:
                dev = self.board_of_hand()
                if dev:
                    try:
                        call("/board/select", {"device": dev}, timeout=30)
                        call("/reconnect", {}, timeout=30)
                    except Exception as x:
                        self.log(f"ladder 4 (board {dev}): {x}")
                    ok = self.connected(90)
            if not ok:                                              # 5 orca-ui (one instance: the same one restarted)
                try:
                    self.ui_restart(board=self.board_of_hand())
                    ok = True
                    steps.append("orca-ui restarted")
                except Exception as x:
                    self.log(f"ladder 5 (restart orca-ui): {x}")
            else:
                steps.append("board reconnected")
            self.stream.close()
            self.stream = Stream()
        if "turntable" in repr(e) or "plate" in repr(e) or any("orca-ui" in x or "board" in x or "bus" in x for x in steps):
            self.reconnect_plate()                                  # 6 re-home the plate
            steps.append("plate re-homed")
        if any("orca-ui" in x or "board" in x or "bus" in x or "recalibrated" in x for x in steps):
            self.mount_due = True                                   # 7 mount check before the next block
        self.log(f"recovered from {type(e).__name__} in {st['name']}: {', '.join(steps) or 'torque off and wait'}; resuming")
        self.note(f"recovered in {st['name']}: {', '.join(steps) or 'torque off and wait'}; resuming at the next unfinished pose")

    def mount_check(self, run: str) -> None:
        """One zero pose with the mount solved free, in the next free MC session (precreated, so the
        workers know it): after a reconnect or a recalibration the analysis checks the fixed mount."""
        free = [c for c in sorted(STUDY.glob(f"sessions/{self.tag}-MC*"))
                if not json.loads((c / "plan.json").read_text())["configs"]]
        self.mount_due = False
        if not free:
            self.log("mount check: no free MC session left")
            return
        s = free[0]
        plan = json.loads((s / "plan.json").read_text())
        plan.update(calibration=run, configs=[{"id": "zero", "q": {}, "kind": "repeat"}])
        (s / "plan.json").write_text(json.dumps(plan, indent=1))
        self.log(f"mount check -> {s.name}")
        collect.run(s, log=self.log)

    def safe_off(self) -> None:
        for path in ("/torque/disable", "/visual-calibration/turntable/torque-off"):
            try:
                call(path, {}, timeout=20)
            except Exception as e:
                self.log(f"torque off {path}: {e}")

    # steps

    def calibrate(self, step: dict) -> None:
        run = step["run"]
        if (STUDY / f"calib_{run}" / "calibration.yaml").exists():
            self.log(f"{run} already archived")
            return
        if hw.torque_latched():                  # a calibration drives every motor
            raise Abort(hw.latch_message())
        if call("/status").get("torque_enabled"):
            call("/torque/disable", {})
        # Confirmed unless the step says otherwise: two attempts that agree, a third to settle a
        # disagreement (orca_core's calibration_routine), each with the wrist when forced.
        params = {"confirm": True, **step.get("params", {})}
        call("/operation/calibrate/start", {"params": params})
        t0 = time.time()
        while True:
            op = call("/operation").get("operation") or {}
            beat(f"calibrate {op.get('phase')}")
            if op.get("state") in ("done", "error") or not op:
                break
            if time.time() - t0 > CALIBRATE_LIMIT_S:
                call("/operation/stop", {})       # a stopped confirmed calibration writes nothing
                raise Abort(f"orca_core calibration did not finish in {CALIBRATE_LIMIT_S / 60:.0f} min")
            time.sleep(2)
        if op.get("state") != "done":
            raise Abort(f"orca_core calibration ended {op.get('state')}: {op.get('error') or op.get('detail')}")
        t1 = time.time()
        while time.time() - t1 < 120:
            st = call("/status")
            if st.get("state") == "connected" and not st.get("leaving_maintenance"):
                break
            beat("waiting for the hand after calibration")
            time.sleep(2)
        else:
            raise Abort("the hand did not come back after orca_core's calibration")
        log = call("/operation/log")
        out = STUDY / f"calib_{run}"
        self.archive_hand(out)
        (out / "operation_log.json").write_text(json.dumps(log, indent=1))
        self.check_archive(out)
        call("/torque/disable", {})
        self.log(f"orca_core calibration done in {time.time() - t0:.0f} s -> calib_{run}")

    def snapshot(self, step: dict) -> None:
        """The hand's current orca_core calibration archived as calib_<run> (no new calibration),
        checked: the linear map from those files must give orca_core's live estimate."""
        from hand_study.mapping import HAND_MAP
        out = STUDY / f"calib_{step['run']}"
        if not (out / HAND_MAP).exists():                   # written last: the archive is complete
            self.archive_hand(out)
        self.check_archive(out)
        self.log(f"calibration archived as calib_{step['run']} (matches the live estimate)")

    def archive_hand(self, out: Path) -> None:
        """The connected hand's calibration as orca_core uses it, into `out`: hand_map.yaml (each
        joint's motor, direction and range in force, from orca-ui's /hand/info, and the hardware
        version in force, from its /status) and the files of the
        hand's folder (orca_core 0.14 keeps them in <ORCA_HOME>/hands/<id>/; the config is the
        packaged model's and holds no hand's numbers)."""
        import yaml
        from hand_study.mapping import HAND_FILES, HAND_MAP, hand_map, stored_in_force
        m = hand_map(call("/hand/info"), call("/status"))      # /status: the hardware version in force
        held = stored_in_force(Path(m["folder"]), m["model"]) if m["folder"] else {}
        if not (held.get("motor") or {}).get("doc"):
            raise Abort(f"no calibration on file for the connected hand ({m['hand']}, folder {m['folder']})")
        out.mkdir(parents=True, exist_ok=True)
        for f in HAND_FILES:
            if (Path(m["folder"]) / f).exists():
                shutil.copy2(Path(m["folder"]) / f, out / f)
        if held["motor"]["in_force"] == "board":       # in force from the board: archived as it is in force
            (out / "calibration.yaml").write_text(yaml.safe_dump({**held["motor"]["doc"], "source": "board"},
                                                                 sort_keys=False))
        ranges = held.get("ranges") or {}
        if ranges.get("in_force") == "board" and ranges.get("doc"):
            # The board's ranges (and the joint map beside them) are the ones in force: archived as they are.
            (out / "joint_ranges.yaml").write_text(yaml.safe_dump({**ranges["doc"], "stored_on": "board"},
                                                                  sort_keys=False))
        (out / HAND_MAP).write_text(yaml.safe_dump(m, sort_keys=False))

    def check_archive(self, out: Path) -> None:
        """The linear map rebuilt from the archive must give orca_core's live estimate."""
        from hand_study.mapping import LinearMap
        L = LinearMap(out)
        m = call("/motors/direct")["motors"]
        mine = L.joints_of([x["id"] for x in m], [x["position"] for x in m])
        live = Hand(self.stream).estimate()
        off = {j: round(mine[j] - live[j], 2) for j in mine if j in live and abs(mine[j] - live[j]) > 0.5}
        if off or not live:
            raise Abort(f"{out.name} does not match the live estimate: {off or 'no estimate'}{self.not_in_force(out)}")

    @staticmethod
    def not_in_force(out: Path) -> str:
        """Why an archive may not match: the hand's files changed since it connected (new joint ranges
        or calibration on file are put in force at the next connect)."""
        import yaml
        from hand_study.mapping import HAND_MAP, measured_in_force, same_ranges, stored_ranges
        ran = yaml.safe_load((out / HAND_MAP).read_text()) or {}
        try:
            on_file = stored_ranges(Path(ran["folder"]), ran["model"])
        except (KeyError, TypeError, ValueError, OSError):
            return ""
        if same_ranges(on_file, measured_in_force(ran)):
            return ""
        return ("; the joint ranges on file for this hand are not the ones in force yet: reconnect the hand "
                "in orca-ui (they take effect at connect), then run again")

    def mount(self, step: dict) -> None:
        """The baseline pose's solved mount, fixed in every later block's plan. A run solved by a Mac
        waits MOUNT_DEFER_S for it, then goes on taking photos with the mount deferred (deferred_mount
        checks it, with the same gate, once the baseline is solved, before any fit)."""
        e = Path(step["from"]) / "configs" / "zero" / "est.json"
        t0 = time.time()
        while not e.exists():
            self.baseline_failed(e)
            waited = time.time() - t0
            self.mark_wait(waited)
            # Deferred when no Mac is there to solve it (after MOUNT_DEFER_S), or one is but has not in
            # MOUNT_WAIT_S: a Mac at work gets the baseline's time a local worker would.
            if self.remote and (waited > MOUNT_WAIT_S or waited > MOUNT_DEFER_S and not self.mac_connected()):
                self.save(mount_deferred=step["name"])
                self.log(f"mount: the baseline is not solved after {waited / 60:.0f} min ({self.remote_line()}); "
                         "the run goes on taking photos and checks the mount once a Mac has solved it")
                self.note("mount deferred: no Mac has solved the baseline yet; the photos go on")
                self.extend_deadline(time.time() - t0)
                self.operator_continue(waited, "the baseline")   # the photos move the hand
                return
            if not self.remote and waited > MOUNT_WAIT_S:
                raise Abort("the baseline pose was not solved in 30 min")
            self.check_workers()
            beat("waiting for the baseline solve" + (f" ({self.remote_line()})" if self.remote else ""))
            time.sleep(10)
        if self.remote:
            self.extend_deadline(time.time() - t0)
        self.fix_mount(step, e)
        self.operator_continue(time.time() - t0, "the baseline")

    def baseline_failed(self, est: Path) -> None:
        """A Mac's solve of the baseline failed (est.json.error; a Mac's lanes do not try a failed pose
        again, worker --skip-errors): the mount cannot be found, the run ends."""
        err = est.with_name("est.json.error")
        if self.remote and err.exists():
            last = (err.read_text().strip().splitlines() or ["?"])[-1]
            raise Abort(f"the baseline pose could not be solved: {last[:200]}")

    def deferred_mount(self, wait: bool) -> None:
        """The mount a remote run deferred (mount): checked now if the baseline is solved; with `wait`,
        waited for first (no limit, not counted against the deadline). Raises MountStop as mount does."""
        name = self.state.get("mount_deferred")
        if not name:
            return
        step = next(st for st in self.spec["steps"] if st["name"] == name)
        e = Path(step["from"]) / "configs" / "zero" / "est.json"
        t0 = time.time()
        while not e.exists():
            self.baseline_failed(e)
            if not wait:
                return
            self.mark_wait(time.time() - t0)
            self.remote_log(f"{name}: waiting for the baseline's solve")
            beat(f"waiting for the baseline solve ({self.remote_line()})")
            time.sleep(10)
        self.extend_deadline(time.time() - t0)
        self.log("mount: the baseline is solved now, the deferred mount is checked")
        self.fix_mount(step, e)
        self.save(mount_deferred=None)

    def operator_continue(self, waited_s: float, what: str) -> None:
        """After a remote run waited REMOTE_HOLD_S or longer for a Mac, nothing moves until the
        operator says Continue on the console (the night's pause: night/<tag>.paused.json, kind
        "continue", answered as a stuck plate's Try again): the Mac may come back hours later, with
        nobody at the rig. No time limit (the console's Stop ends the run); not counted against the
        deadline. A run without the console (a research night) goes on."""
        p = hw.PAUSE
        waited_s = max(waited_s, self.need_continue)
        if not self.remote or p is None or waited_s < REMOTE_HOLD_S:
            return
        t0 = time.time()
        ev = {"id": f"{t0:.3f}", "kind": "continue", "since": t0, "waited_s": round(waited_s), "what": what,
              "text": f"after {waited_s / 60:.0f} min waiting for a Mac ({what}): the rig moves the hand next"}
        p.resume.unlink(missing_ok=True)
        p.show(ev)
        self.log(f"{ev['text']}: waiting for the operator's Continue on the console (nothing moves till then)")
        self.note("waiting for the operator's Continue after the wait for a Mac")
        try:
            while not p.answered(ev["id"]):
                beat("waiting for the operator's Continue")
                time.sleep(2)
        finally:
            p.clear()
        self.need_continue = 0.0
        self.extend_deadline(time.time() - t0)
        self.log(f"Continue from the operator after {(time.time() - t0) / 60:.1f} min: the run goes on")

    def mark_wait(self, waited_s: float) -> None:
        """A remote run has waited `waited_s` for a Mac with nothing coming in: from REMOTE_HOLD_S on,
        the hand moves no more (show_progress, the next photos, a failure's end pose) until the
        operator's Continue (operator_continue)."""
        if self.remote and hw.PAUSE is not None and waited_s >= REMOTE_HOLD_S:
            self.need_continue = max(self.need_continue, waited_s)

    @staticmethod
    def mac_connected() -> bool:
        return bool((remote.run_status(STUDY) or {}).get("connected"))

    def remote_line(self) -> str:
        return (remote.run_status(STUDY) or {}).get("text") or "solved by a Mac"

    def remote_log(self, what: str) -> None:
        """While a remote run waits for a Mac: its state in the night's log every REMOTE_LOG_S."""
        if time.time() - self._remote_said >= REMOTE_LOG_S:
            self._remote_said = time.time()
            self.log(f"{what}: {self.remote_line()}")

    def extend_deadline(self, waited_s: float) -> None:
        """A remote run's wait for a Mac does not count against its deadline."""
        if self.remote and waited_s > 0:
            self.deadline += waited_s
            self.save(deadline=self.deadline)

    def fix_mount(self, step: dict, e: Path) -> None:
        """The baseline's solve `e`: the mount gate (MountStop), then the mount fixed in the plans."""
        est = json.loads(e.read_text())
        why, warned = self.mount_suspect(est)
        side, limit = self.baseline_gate()
        record = {"mount": est["mount"], "rms_px": est["rms_px"], "side": side, "baseline_max_px": limit,
                  "from": str(e), **({"mask_warnings": warned} if warned else {})}
        stopped_by = (["rms_gate"] if est["rms_px"] > limit else []) + (["mount_suspect"] if why else [])
        if stopped_by:
            # Written on a stop too, saying which check stopped it: the rms gate (over the side's
            # hand_study.baseline_max_px) and/or mount_suspect (why: the masks' texts).
            record = {**record, "passed": False, "stopped_by": stopped_by,
                      "run_kind": "check" if any(st.get("kind") == "check" for st in self.spec["steps"])
                      else "measurement",
                      **({"suspect": why} if why else {})}
            (STUDY / f"mount_{self.tag}.json").write_text(json.dumps(record, indent=1))
            self.log(f"mount stop: baseline rms {est['rms_px']} px (a {side} hand's limit {limit:g}), suspect "
                     f"{why or None}" + (f"; {MOUNT_HINT[side]}" if not why else ""))
            raise MountStop(record)
        if warned:
            self.log(f"mount check: masks flagged, the run goes on (rms {est['rms_px']:.2f} px; hand_study.mask_only: "
                     f"warn): {'; '.join(warned)}")
        for st in self.spec["steps"]:
            if st.get("session"):
                pp = Path(st["session"]) / "plan.json"
                plan = json.loads(pp.read_text())
                if plan.get("mount") == "pending":
                    plan["mount"] = est["mount"]
                    paths.write_json(pp, plan)      # whole: a remote worker may be copying it
        (STUDY / f"mount_{self.tag}.json").write_text(json.dumps({**record, "passed": True}, indent=1))
        self.log(f"mount {est['mount']} (baseline rms {est['rms_px']} px) fixed in the later plans")
        from hand_study import estimate, views
        if self.spec.get("travel"):
            views.TRAVEL = tuple(self.spec["travel"])
        if estimate.FULL_ONLY:
            todo = [Path(st["session"]) for st in self.spec["steps"] if st.get("session") and st["name"] != step["name"]
                    and not json.loads((Path(st["session"]) / "plan.json").read_text()).get("views_planned")
                    and json.loads((Path(st["session"]) / "plan.json").read_text()).get("mount") == est["mount"]]
            views.main(todo, log=self.log)

    @staticmethod
    def baseline_gate() -> tuple[str, float]:
        """(side, worst baseline rms px) of this run's hand: its side's limit (the rig's
        hand_study.baseline_max_px), so a hand mounted turned 180° stops the run."""
        from hand_study.estimate import run_side
        from visual_calibration.rig_config import RigConfig
        side = run_side()
        return side, RigConfig.load(rig_id=paths.run_rig_id()).baseline_max_px(side)

    @staticmethod
    def mount_suspect(est: dict) -> tuple[list[str], list[str]]:
        """Why the baseline pose may not fix the mount, and what is only warned of (texts): with the
        rig's hand_study.mask_only "warn", a view's mask too much not hand (estimate.suspect's kind
        "mask_only", whatever limit the solve used) is warned of; masks missing fingers and the rest
        (an older est.json's texts among them) still count."""
        from hand_study.analysis import suspect_texts
        from visual_calibration.rig_config import RigConfig
        why = list(est.get("suspect") or [])
        if RigConfig.load(rig_id=paths.run_rig_id()).hand_study["mask_only"] != "warn":
            return suspect_texts(why), []
        mask = [isinstance(w, dict) and w.get("kind") == "mask_only" for w in why]
        return (suspect_texts([w for w, m in zip(why, mask) if not m]),
                suspect_texts([w for w, m in zip(why, mask) if m]))

    def preflight(self, step: dict) -> None:
        """The hand the spec names is the one connected, every motor answers without error, the
        plate and camera are there, the disk has room."""
        st = call("/status")
        hand = (call("/hand/info").get("hand") or {}).get("id")         # orca_core's hand id (its folder's name)
        if self.study_map_on():                                          # a study must see orca_core's own map
            call("/visual-calibration/study-map", {"mode": "off"})
            self.log("preflight: the study map was on in orca-ui; switched to standard")
        want = self.spec.get("hand")
        if st.get("state") != "connected":
            raise Abort(f"hand not connected: {st.get('state')}")
        if want and hand != want:
            raise Abort(f"connected hand is {hand!r}, not {want}")
        cfg = f"{st.get('model')} on {connected_port(st)}"
        m = call("/motors/direct")["motors"]
        bad = [x["id"] for x in m if x["hw_error"]]
        if len(m) != 17 or bad:
            raise Abort(f"motors: {len(m)} found, in error {bad}")
        if not call(TT_STATE).get("connected"):
            self.reconnect_plate()
        rig = self.check_rig()
        import shutil as sh
        free = sh.disk_usage(Path.home()).free / 1e9
        self.log(f"preflight: {want} connected ({cfg}), 17 motors ok, hottest {max(x['temp_c'] for x in m):.0f} °C, "
                 f"plate {call(TT_STATE).get('angle')}, {rig}, {free:.0f} GB free")

    def check_rig(self) -> str:
        """The rig calibration this run's solves use is on file (in the rig's folder, or the one left
        in the checkout) and is the one orca-ui uses: the same file, calibrated at the same time."""
        from visual_calibration.rig_config import RigConfig, RigConfigError
        try:
            rig = RigConfig.load(rig_id=paths.run_rig_id())
            path = rig.calibration_path
        except RigConfigError as e:
            raise Abort(f"rig calibration: {e}") from e
        at = rig.load_calibration().get("calibrated_at")
        if not at:
            raise Abort(f"no rig calibration at {path}: calibrate the rig (motor, 1a, 1b) before measuring a hand")
        ui = call("/visual-calibration/status")
        theirs = ui.get("calibration_path")
        if not theirs or os.path.realpath(theirs) != os.path.realpath(path) or ui.get("calibrated_at") != at:
            raise Abort(f"orca-ui uses the rig calibration {theirs or '(not reported)'} of {ui.get('calibrated_at')}, "
                        f"this run {path} of {at}: run both on the same rig and ORCA_HOME, and restart orca-ui "
                        f"after a new rig calibration")
        return f"rig calibrated {at}"

    @staticmethod
    def study_map_on() -> bool:
        """Whether orca-ui applies a study map; one started without --research-ui has none (404)."""
        try:
            return bool(call("/visual-calibration/study-map").get("enabled"))
        except hw.ApiError as e:
            if ": 404 " in str(e):
                return False
            raise

    def ui_process(self) -> tuple[str | None, str | None, str | None]:
        """(pid, command line, cwd) of the orca-ui on hw.UI's port; the last ones seen are kept, so a
        crashed instance can be started again the same way."""
        port = hw.UI.rsplit(":", 1)[1].split("/")[0]
        pid = subprocess.run(["lsof", "-ti", f"tcp:{port}", "-sTCP:LISTEN"], capture_output=True, text=True).stdout.split()
        if pid:
            pid = pid[0]
            cmd = subprocess.run(["ps", "-o", "command=", "-p", pid], capture_output=True, text=True).stdout.strip()
            cwd = next((l[1:] for l in subprocess.run(["lsof", "-a", "-p", pid, "-d", "cwd", "-Fn"], capture_output=True,
                                                       text=True).stdout.split() if l.startswith("n")), str(Path.home()))
            self.ui_seen = (cmd, cwd)
            return pid, cmd, cwd
        cmd, cwd = getattr(self, "ui_seen", (None, None))
        return None, cmd, cwd

    def ui_restart(self, board: str | None = None) -> None:
        """orca-ui reads a hand's config once, when it adopts the hand: a changed config.yaml takes
        a restart. The running instance's own command line and folder are reused (one instance only);
        `board`: a new --board (the port re-enumerated)."""
        pid, cmd, cwd = self.ui_process()
        if cmd is None:
            raise RuntimeError("no orca-ui seen on the port this night: cannot restart it")
        self.safe_off()
        self.stream.close()
        self.log(f"restarting orca-ui ({cmd} in {cwd})")
        if pid:
            subprocess.run(["kill", pid])
            t0 = time.time()
            while subprocess.run(["kill", "-0", pid], capture_output=True).returncode == 0:
                if time.time() - t0 > 30:
                    subprocess.run(["kill", "-9", pid])
                time.sleep(0.5)
        log = open(UI_STATE / f"orca-ui-dev.{time.strftime('%H%M%S')}.log", "a")
        argv = cmd.split()
        if board and "--board" in argv:
            argv[argv.index("--board") + 1] = board
            self.ui_seen = (" ".join(argv), cwd)
        env = {k: v for k, v in __import__("os").environ.items()
               if k not in ("ORCA_RIG_AUTODETECT", "PYTHONPATH") and not k.startswith("STUDY_")}
        subprocess.Popen(argv, cwd=cwd, stdout=log, stderr=subprocess.STDOUT, env=env, start_new_session=True)
        t0 = time.time()
        while True:
            try:
                if call("/status", timeout=5).get("state") == "connected":
                    break
            except Exception:
                pass
            if time.time() - t0 > 180:
                raise RuntimeError("orca-ui did not come back with the hand in 3 min")
            beat("waiting for orca-ui")
            time.sleep(2)
        self.stream = Stream()
        self.reconnect_plate()
        self.log(f"orca-ui back after {time.time() - t0:.0f} s")

    def wait_for_solves(self, sessions: list[Path], what: str) -> None:
        """Until the solve workers have done (or failed) 97% of the poses of `sessions`, at most 60 min;
        a run solved by a Mac first has its deferred mount checked, then waits with no limit (the Mac
        may be asleep or away: the poses stay queued), the wait not counted against its deadline.
        Meanwhile the hand shows the run's progress (progress_tick); after REMOTE_HOLD_S of a remote
        wait with no result coming in it no longer moves, and the run goes on only on the operator's
        Continue."""
        self.deferred_mount(wait=True)
        t0 = time.time()
        fresh, last = t0, None                    # when a result last came in: a Mac at work is not a stall
        while True:
            if not self.need_continue:
                self.progress_tick()
            n_meta = sum(len(list((s / "configs").glob("*/meta.json"))) for s in sessions)
            n_est = sum(len(list((s / "configs").glob("*/est.json"))) + len(list((s / "configs").glob("*/est.json.error")))
                        for s in sessions)
            if last is not None and n_est > last:
                fresh = time.time()
            last = n_est
            if n_meta and n_est >= 0.97 * n_meta or self.remote and not n_meta:   # a Mac: nothing to wait for
                self.extend_deadline(time.time() - t0)
                self.operator_continue(time.time() - fresh, f"{what}: the poses")
                return
            self.mark_wait(time.time() - fresh)
            if not self.remote and time.time() - t0 > 3600:
                self.log(f"{what}: only {n_est}/{n_meta} solved after 60 min, fitting with those")
                return
            self.check_workers()
            if self.remote:
                self.remote_log(f"{what}: {n_est}/{n_meta} solved")
            beat(f"{what}: waiting for solves {n_est}/{n_meta}" + (f" ({self.remote_line()})" if self.remote else ""))
            time.sleep(15)

    @staticmethod
    def check_workers() -> None:
        """A solve worker that died (run_hand's workers.json) ends the night: nothing would solve its poses."""
        workers = paths.read_json(NIGHT / "workers.json") or []
        dead = [w["log"] for w in workers if not w.get("alive", True) and w.get("returncode") not in (None, -15)]
        if dead:
            raise Abort(f"a solve worker died: see {', '.join(dead)}")

    def ranges(self, step: dict) -> None:
        """The hand's own hard stops from the short block (hardstops), staged as its next
        joint_ranges.yaml in proposed/ beside the fit: run_hand makes them the hand's (in force at its
        next connect) only once the whole run succeeded."""
        from hand_study import hardstops
        sessions = [Path(s) for s in step["from"]]
        self.wait_for_solves(sessions, "ranges")
        res = hardstops.main(sessions, step["run"], hand_id=self.spec["hand"])
        self.log(f"{res['n']} poses: {hardstops.ranges_summary(res['joint_ranges'])}")
        self.note(f"joint ranges staged for {self.spec['hand']}: {', '.join(res['joint_ranges']['recorded']) or 'none'}")

    def compare(self, step: dict) -> None:
        """A hybrid run's comparison (night_quick): the hard stops fitted on each of `fits` (name ->
        sessions, protocols.compare_fits: N07, the hybrid block, both; or hybrid and hybrid+random)
        scored on the held-out block as the accuracy step scores the run's own (quick.check), in
        proposed/compare.json; nothing staged, nothing on the hand. Its failure is said and the run
        goes on: it never costs the run its ranges."""
        from hand_study import compare
        try:
            self.wait_for_solves([Path(s) for v in step["fits"].values() for s in v] + [Path(step["val"])], "compare")
            res = compare.main(step["fits"], Path(step["val"]), step["run"], step.get("production"))
        except Abort:
            raise
        except Exception as e:
            self.log(f"compare FAILED ({e!r}); the run goes on\n{traceback.format_exc()}")
            self.note(f"compare FAILED ({str(e)[:120]}); the run goes on")
            return
        self.log(f"compare on {res['val']}: {compare.line(res)}")
        self.note(f"held-out accuracy by training block: {compare.line(res)}")

    def accuracy(self, step: dict) -> None:
        """The hand's accuracy on the held-out block with the board's ranges and the ranges step's fit
        (quick.check), as proposed/accuracy.json beside its hardstops.json; the joints whose fit is
        clearly worse than the board's keep the board's range (hardstops.keep_board, staged again);
        a measurement whose ranges score too few poses or too high an RMS is not accepted (Abort)."""
        from hand_study import hardstops, quick, scoring
        val = Path(step["from"])
        self.wait_for_solves([val], "accuracy")
        fit = paths.read_json(hardstops.OUT / "hardstops.json")
        res = quick.check(val, step["run"], fit["stops"], (fit.get("joint_ranges") or {}).get("recorded"),
                          **({"joint_map": fit["joint_map"]} if fit.get("joint_map") else {}))
        if self.spec.get("hand") and (res["kept"] or res.get("joint_map") != fit.get("joint_map")):
            # Staged: what quick.check scored (the kept joints on the board's, its map or none).
            fit = hardstops.keep_board(fit, res["kept"], self.spec["hand"],
                                       **({"joint_map": res.get("joint_map")} if fit.get("joint_map") else {}))
            res["joint_ranges"] = fit["joint_ranges"]
        paths.write_json(hardstops.OUT / "accuracy.json", res)
        rep = res["report"]
        self.log(f"accuracy: {scoring.line(rep['board'], rep['chosen'])}; the fit alone {rep['fit']['rms']}"
                 + (f"; the board's range kept for {', '.join(f'{j} ({w})' for j, w in res['kept'].items())}"
                    if res["kept"] else "") + f"; verdict {res['verdict']}" + (f": {res['why']}" if res["why"] else "")
                 + (f"; above their own warn level: {self._warn_line(res['joint_warn'])}" if res.get("joint_warn") else ""))
        if res.get("joint_warn"):
            self.note(f"held-out RMS above the joint's own warn level: {', '.join(res['joint_warn'])}")
        if res["kept"]:
            self.note(f"board's range kept for {', '.join(res['kept'])}: the fit was clearly worse on the held-out poses")
        if res["verdict"] == "fail":
            raise Abort(f"the measurement is not accepted: {res['why']}")

    def check(self, step: dict) -> None:
        """The check after a measurement (night_check): the accuracy per joint on its poses with the
        ranges in force now (quick.in_force), as proposed/check.json beside the measured run's own. A
        pose not solved well is taken again (same target, new photos; the old ones kept in retakes/),
        at most night_check.CHECK_RETAKES times (`attempts`: how often each was taken for a solve, from
        retakes/, so a resumed night counts on). A joint over its limit is checked again: every check
        pose photographed once more (night_check.RECHECKS) and the joint scored on the new photos; it
        fails only when it is over its limit there too (`recheck`); one the new photos cannot tell is
        "not measured" (reported, not failed). The verdict (scoring.check_verdict) on the joints as
        re-checked, the commanded error, the motor error and the poses solved: a fail ends the night (Abort)."""
        from hand_study import hardstops, night_check, protocols, quick, scoring
        val = Path(step["from"])
        of = Path(step["of"]) if step.get("of") else None
        measured = paths.read_json(of / "proposed" / "accuracy.json") if of else {}
        if of and measured:
            measured["stops"] = (paths.read_json(of / "proposed" / "hardstops.json") or {}).get("stops") or {}
        ids = [c["id"] for c in json.loads((val / "plan.json").read_text())["configs"]] if (val / "plan.json").exists() else []
        for retake in range(night_check.CHECK_RETAKES + 1):
            self.wait_for_solves([val], "check")
            res = quick.in_force(val, step["run"], night_check.CHECK_MIN_SOLVED, measured or None)
            if not res["unsolved"] or retake == night_check.CHECK_RETAKES:
                break
            self.retake(val, res["unsolved"], retake + 1)
        ids = ids or sorted({p.parent.name for p in val.glob("configs/*/meta.json")} | set(res["unsolved"]))
        attempts = {p: 1 + len(retakes_of(val, p)) for p in ids}
        if res.get("failed") and getattr(night_check, "RECHECKS", 0):
            first = res
            self.log(f"check: over their limit {', '.join(self._joint_line(first['joints'], j) for j in first['failed'])}; "
                     "every check pose photographed again")
            self.retake(val, [p.parent.name for p in sorted(val.glob("configs/*/meta.json"))
                              if not protocols.is_repeat(p.parent.name)], "recheck")
            self.wait_for_solves([val], "check")
            again = quick.in_force(val, step["run"], night_check.CHECK_MIN_SOLVED, measured or None)
            joints = dict(first["joints"])
            for j in first["failed"]:
                joints[j] = {**again["joints"][j], "first": first["joints"][j]}
            failed = [j for j in first["failed"] if joints[j]["state"] == "fail"]
            unknown = [j for j in first["failed"] if joints[j]["state"] == "not measured"]
            res = {**first, "joints": joints, "failed": failed,
                   "not_measured": [*first.get("not_measured", []), *unknown],
                   "recheck": {"joints": first["failed"], "n": again["n"], "poses": again["poses"],
                               "accuracy": again["accuracy"],
                               "passed": [j for j in first["failed"] if joints[j]["state"] == "pass"],
                               "not_measured": unknown}}
            res["verdict"] = scoring.check_verdict(res)       # the joints as re-checked
            res["ok"] = res["verdict"]["state"] != "fail"
        res["attempts"] = attempts
        res["of"] = str(of) if of else None
        hardstops.OUT.mkdir(parents=True, exist_ok=True)
        paths.write_json(hardstops.OUT / "check.json", res)
        a, m = res["accuracy"]["all"] or {}, (res["measured_after"] or {}).get("all") or {}
        v = res.get("verdict") or scoring.check_verdict(res)
        self.log(f"check on {res['n']} of {res['poses']} poses solved well: rms {a.get('rms')} deg, max {a.get('max')} "
                 f"deg (the measurement's held-out: rms {m.get('rms')}, max {m.get('max')})"
                 + (f"; failed: {', '.join(self._joint_line(res['joints'], j) for j in res['failed'])}" if res.get("failed") else "")
                 + (f"; not measured: {', '.join(res['not_measured'])}" if res.get("not_measured") else "")
                 + (f"; in force otherwise than measured: {', '.join(res['differs'])}" if res["differs"] else "")
                 + f"; verdict {v['state']}"
                 + (f" (commanded error {v['steer']} deg)" if v.get("steer") is not None else "")
                 + (f"; look at: {'; '.join(v['look_at'])}" if v.get("look_at") else ""))
        if not res["ok"]:
            from hand_study.run_hand import check_failed
            raise Abort(check_failed(res))

    @staticmethod
    def _warn_line(warn: dict) -> str:
        return ", ".join(f"{j} {w['rms']}° (warns over {w['level']}°)" for j, w in warn.items())

    @staticmethod
    def _joint_line(joints: dict, j: str) -> str:
        d = joints[j]
        return f"{j} {d.get('rms')}° (limit {d.get('limit')}°)"

    # --- the hand's progress pose (progress_pose) -------------------------------------------------

    def progress_on(self) -> bool:
        """A hand run started by orca-ui (its measurement or its camera check), not a research night."""
        return bool(os.environ.get(paths.CONSOLE_ENV)) and any(
            st["kind"] in ("accuracy", "check") for st in self.spec.get("steps", []))

    def is_check(self) -> bool:
        return any(st["kind"] == "check" for st in self.spec.get("steps", []))

    def progress_tick(self) -> None:
        """Once every photo block is done: the stage the run is at (progress_pose), shown."""
        from hand_study import progress_pose
        if not self.progress_on():
            return
        blocks = [st for st in self.spec.get("steps", []) if st["kind"] == "collect" and st.get("session")]
        if not blocks or any(st["name"] not in self.state["done"] for st in blocks):
            return
        if self.is_check():
            self.show_progress("index_middle_ring")
            return
        taken = solved = 0
        for st in blocks:
            for d in Path(st["session"]).glob("configs/*"):
                if (d / "meta.json").exists():
                    taken += 1
                    solved += (d / "est.json").exists() or (d / "est.json.error").exists()
        unsolved = max(taken - solved, 0)
        if self.unsolved_at_start is None:
            self.unsolved_at_start = unsolved
        self.show_progress(progress_pose.measure_stage(unsolved, self.unsolved_at_start))

    def show_progress(self, stage: str) -> None:
        """Pose the hand at `stage` (never back to an earlier one), then let it go, torque off. Done
        again when the run moved the hand since (pose_held False). Skipped while the plate moves, a
        motor is warm or reports an error, or the bus is stuck; every move planner-checked along its
        way (progress_pose.route). A failure is logged, never the run's; after POSE_TRIES failures
        of a stage the hand is left as it is until the next stage."""
        from hand_study import progress_pose
        if progress_pose.rank(stage) < progress_pose.rank(self.pose_stage):
            stage = self.pose_stage
        if stage == self.pose_stage and self.pose_held:
            return
        if self.torque_off_seen(f"progress pose {stage}"):
            return
        if self.need_continue:                    # a long wait for a Mac (a mount stop, a failed baseline
            self.operator_continue(0.0, f"before the hand's {stage} pose")   # after it): nobody may be there
        if stage == "open":
            self.pose_stage, self.pose_held = stage, True
            return
        if hw.PLATE_MOVING[0] > time.time():
            return
        tries = self.__dict__.setdefault("_pose_tries", {})
        tries[stage] = tries.get(stage, 0) + 1
        if tries[stage] > progress_pose.POSE_TRIES:
            self.log(f"progress pose {stage}: given up after {progress_pose.POSE_TRIES} tries")
            self.pose_stage, self.pose_held = stage, True
            return
        hand, enabled = Hand(self.stream), False
        try:
            if hw.BUS_STUCK[0]:
                self.log(f"progress pose {stage}: skipped, the bus is stuck")
                return
            motors = hand.motors()["motors"]
            if any(x.get("hw_error") for x in motors):
                self.log(f"progress pose {stage}: skipped, a motor reports an error")
                return
            hot = hand.hottest()
            if hot >= hw.PAUSE_TEMP_C:
                self.log(f"progress pose {stage}: skipped, a motor is at {hot:.0f} °C")
                return
            rom = {j: ROM_OF(j) for j in collect_joints()}
            free = self.planner_free()
            # rock on (a failed run's hand, the likeliest to be off): its pose with room to spare
            pick = self.planner_clear(progress_pose.ROCK_CLEARANCE_MM) if stage == "rock" else free
            q = progress_pose.collision_free(progress_pose.target(stage, rom), pick)
            tucked = False
            if q is None and stage in ("fist", "rock"):
                q = progress_pose.collision_free(progress_pose.target(stage, rom, thumb=False), pick)
                tucked = q is not None
            if q is None:
                self.log(f"progress pose {stage}: skipped, the planner finds it colliding")
                self.pose_stage, self.pose_held = stage, True
                return
            enabled = True
            hand.torque(True)
            way = progress_pose.route(hand.target, q, free)
            if way is None and stage == "rock" and not tucked:
                # the thumb cannot get over the middle and ring from here: it stays tucked at rest
                q = progress_pose.collision_free(progress_pose.target(stage, rom, thumb=False), pick)
                way, tucked = (progress_pose.route(hand.target, q, free), True) if q is not None else (None, False)
            if way is None:
                self.log(f"progress pose {stage}: skipped, no collision-free way there")
                self.pose_stage, self.pose_held = stage, True
                return
            if tucked:
                self.log(f"progress pose {stage}: the thumb cannot close over the fingers safely on this hand; "
                         "it stays tucked at rest")
            for p in way:
                hand.move(p, progress_pose.SPEED_DEG_S)
            time.sleep(0.5)
            self.pose_stage, self.pose_held = stage, True
            name = "rock on (failed or stopped)" if stage == "rock" else stage.replace("_", " + ")
            via = [("through the open hand" if not any(p.values()) else "the thumb last") for p in way[:-1]]
            self.log(f"progress pose: {name}" + (f" ({', then '.join(via)})" if via else ""))
        except Exception as e:
            self.log(f"progress pose {stage}: not shown ({e!r})")
        finally:
            try:
                if enabled:                      # even when the enable itself failed half-way
                    hand.torque(False)
            except Exception as e:
                self.log(f"progress pose: torque off failed ({e!r})")
        self.torque_off_seen(f"progress pose {stage}")   # the operator's torque off during this pose

    def torque_off_seen(self, what: str) -> bool:
        """Whether the torque went off by the operator or an E-STOP during the run (hw.TORQUE_LATCH):
        then `what` is not done, said once, and the run's state keeps it (`torque_off`). The run goes on
        with what does not move the hand; a progress pose is never shown again."""
        lat = hw.torque_latched()
        if lat is None:
            return False
        if not self.state.get("torque_off"):
            self.log(f"WARNING: {hw.latch_message()}. {what} not shown; the run goes on without moving the hand")
            self.save(torque_off={**lat, "during": what})
        self.pose_held = True                    # nothing to pose again
        return True

    def planner_clear(self, mm: float):
        """The planner's check of a pose with `mm` of room beyond every pair's margin (the collider
        looking that far: it reports only pairs within its horizon); the plain check when the planner
        in use has no clearance (a stand-in)."""
        free = self.planner_free()
        collider = getattr(free, "__self__", None)
        if getattr(collider, "clearance", None) is None:
            return free
        from hand_study.configs import MARGIN_MM, REST
        horizon = max(getattr(collider, "margin", {}).values(), default=MARGIN_MM) + mm + 1.0
        return lambda q: collider.clearance({**REST, **q}, horizon=horizon)[0] >= mm

    def planner_free(self):
        """The motion planner's collision check of a pose (plan.Builder), loaded once."""
        if self._free is None:
            from hand_study.plan import Builder
            self._free = Builder().c.free
        return self._free

    def run_failed(self) -> bool:
        """Whether a night that ran every step still failed: cut short by its deadline, a step that
        failed (a resilient night goes on), or a camera check whose verdict is FAIL though its step
        ended (run_hand.check_outcome: the ranges in force are not the measured ones)."""
        if self.state.get("cut_short") or any(isinstance(d, dict) and d.get("failed") for d in self.state["done"].values()):
            return True
        from hand_study import hardstops
        if self.is_check():
            res = paths.read_json(hardstops.OUT / "check.json") or {}
            return not res.get("ok") or bool(res.get("differs"))
        fit = paths.read_json(hardstops.OUT / "hardstops.json") or {}
        # as run_hand.outcome: a measurement without a fit, or whose fit recorded no joint's range,
        # did not succeed (its `finish` failing after the night is run_hand's: it poses rock on then)
        return not (fit.get("joint_ranges") or {}).get("path")

    def suspect(self) -> dict | None:
        """The motor problem of this run that keeps the hand from any end pose (hw.HAND_SUSPECT,
        kept in the state), or None."""
        return self.state.get("hand_suspect") or hw.HAND_SUSPECT[0]

    def progress_end(self, failed: bool | None = None) -> None:
        """The pose the run ends with (progress_pose.final_stage): a pass a fist (index and middle
        when another run follows), a failure "rock on" (`failed`, else run_failed); none after the
        operator's torque off or an E-STOP, and none after a motor problem in the run (suspect: a
        fault, a lost turn, a stuck joint or bus; its frame is not trusted). Never the run's
        failure: show_progress logs its own."""
        from hand_study import progress_pose
        if not self.progress_on():
            return
        if self.suspect():
            self.log(f"end pose: not shown, the hand had a motor problem in the run ({self.suspect().get('why')})")
            return
        stage = progress_pose.final_stage(is_check=self.is_check(), then=os.environ.get(progress_pose.THEN_ENV),
                                          failed=self.run_failed() if failed is None else failed,
                                          latched=hw.torque_latched() is not None or bool(self.state.get("torque_off")))
        if stage is not None:
            self.show_progress(stage)
            if self.pose_stage == stage:         # shown (or found colliding): an end pose after it is not
                self.save(end_stage=stage)

    def end_pose(self, stage: str) -> bool:
        """Pose the hand at `stage` after the run ended (run_hand --end-pose: the console ended the run,
        or a step of the one button after it failed), with the guards the run had: not when the run's
        state (read from its file: __init__ forgets a latch to resume) saw the torque go off or a motor
        problem, not on another hand than the run's, not while the plate turns or the bus is stuck.
        The run's state is left as it is. Whether it was posed."""
        on_file = paths.read_json(self.state_path) or {}
        faults = NIGHT / f"{self.tag}-faults.jsonl"   # hw.FaultLog: written before any reboot
        why = ("the torque went off during the run" if on_file.get("torque_off") else
               f"the hand had a motor problem in the run ({on_file['hand_suspect'].get('why')})"
               if on_file.get("hand_suspect") else
               "the run logged a motor fault" if faults.exists() and faults.read_text().strip() else
               "the run already ended in it" if on_file.get("end_stage") == stage else None)
        if why is None:
            want = paths.run_info().get("hand")
            have = ((call("/hand/info") or {}).get("hand") or {}).get("id")
            why = f"the hand connected is {have!r}, not the run's {want!r}" if want and have != want else None
        if why is None and (Turntable().state() or {}).get("busy"):
            why = "the plate is turning"
        if why is None:
            watch = hw.BusWatch(self.log)            # what the run's watcher would say: the bus erring now
            time.sleep(BUS_LOOK_S)
            watch.close()
            why = "the bus reports errors" if hw.BUS_STUCK[0] else None
        if why is not None:
            self.log(f"end pose {stage}: not shown, {why}")
            return False
        self.save = lambda **kv: None                # the run's record stays the run's
        self.stream = Stream()
        try:
            self.pose_held = False
            self.show_progress(stage)
        finally:
            self.stream.close()
        return self.pose_stage == stage and self.pose_held

    def fail_pose(self, e: BaseException) -> None:
        """A run that aborted ends in "rock on" only after a harmless failure (a mount stop, a check
        FAIL, a plain step error, an unanswered stuck plate): not after a safety stop (heat that would
        not cool, the hand and plate moving together), not on an interrupt (the process is being
        ended), not after a motor problem (a fault, a lost turn, a stuck joint that kept coming, a
        stuck bus: in `e`'s chain or earlier in the run, hw.HAND_SUSPECT; its frame is not trusted),
        not after the torque latched (progress_end); every other guard is show_progress's own."""
        if isinstance(e, hw.Safety) or not isinstance(e, Exception):
            return
        cause = hw.suspect_cause(e)
        if cause is not None:
            hw.suspect_hand(f"{type(cause).__name__}: {cause}")
            self.save(hand_suspect=hw.HAND_SUSPECT[0])
        try:
            self.progress_end(failed=True)
        except Exception as x:
            self.log(f"progress pose rock: not shown ({x!r})")

    def retake(self, session: Path, poses: list[str], n) -> None:
        """Photograph `poses` of `session` again, at the same targets: their earlier photos and solve
        go to retakes/<pose>-<k> (a retake for a solve, `n` an int: k the next number free, retakes_of)
        or retakes/<pose>-<n>[-2, -3 ...] (`n` a name, "recheck"), never into or over an earlier look:
        a resumed night keeps them all. The collection then takes them as not taken yet."""
        self.pose_held = False                       # the collection moves the hand
        kept = session / "retakes"
        kept.mkdir(exist_ok=True)
        for p in poses:
            if not (session / "configs" / p).exists():
                continue
            if isinstance(n, int):
                dst = kept / f"{p}-{max(n, 1 + len(retakes_of(session, p)))}"
            else:
                dst, k = kept / f"{p}-{n}", 1
                while dst.exists():
                    k += 1
                    dst = kept / f"{p}-{n}-{k}"
            shutil.move(str(session / "configs" / p), str(dst))
        self.log(f"{session.name}: not solved well, taken again (retake {n}): {', '.join(poses)}")
        collect.run(session, log=self.log)

    def refit(self, step: dict) -> None:
        """The hand's own hard stops from the short block (hardstops.fit), written into its
        config.yaml (joint_roms only; the old one kept as config.<backup>.yaml), orca-ui restarted."""
        from hand_study import analysis, hardstops
        sessions = [Path(s) for s in step["from"]]
        self.wait_for_solves(sessions, "refit")
        out = Path(self.spec["protocol_dir"]) if self.spec.get("protocol_dir") else STUDY / "proposed"
        out.mkdir(parents=True, exist_ok=True)
        R = analysis.rows(sessions)
        stops = hardstops.fit(R, step["run_from"])
        cfg = BENCH / "config.yaml"
        backup = BENCH / f"config.{step.get('backup', 'before_refit')}.yaml"
        if not backup.exists():
            shutil.copy2(cfg, backup)
        text, diff = hardstops.proposed_config(backup, stops)
        (out / f"{step['name']}.json").write_text(json.dumps({"n": len(R), "stops": stops, "diff": diff}, indent=1))
        cfg.write_text(text)
        self.log(f"own stops from {len(R)} poses written to {cfg} ({len(diff)} numbers changed; backup {backup.name})")
        self.ui_restart()

    def exercise(self, step: dict) -> None:
        """orca_core's setup motion test (scripts/setup.py run_motion_test): open_hand <-> power_grasp
        (main demo poses as ROM fractions of the config in force, neutral elsewhere), a 0.5 s ramp,
        2 s hold, for step['minutes']; the plate off and still. Cooling pauses do not count."""
        import yaml
        from orca_core.demo_poses import load_demo_poses
        cfg = yaml.safe_load((BENCH / "config.yaml").read_text())
        rom, neutral = cfg["joint_roms"], cfg.get("neutral_position") or {}
        poses = load_demo_poses()["main"].pose_fractions

        def pose(fr):
            q = {j: float(neutral.get(j, 0.0)) for j in rom}
            q.update({j: rom[j][0] + float(f) * (rom[j][1] - rom[j][0]) for j, f in fr.items() if j in rom})
            return {j: min(max(v, rom[j][0]), rom[j][1]) for j, v in q.items()}
        seq = [pose(poses["open_hand"]), pose(poses["power_grasp"])]
        call("/visual-calibration/turntable/torque-off", {}, timeout=20)
        hand = Hand(self.stream)
        hand.torque(True)
        done, k, logp = float(self.state.get("exercise_s", {}).get(step["name"], 0.0)), 0, NIGHT / f"{self.tag}-{step['name']}.jsonl"
        try:
            while done < step["minutes"] * 60:
                t0 = time.time()
                goal = seq[k % 2]
                span = max(abs(goal[j] - hand.target.get(j, 0.0)) for j in goal)
                hand.move(goal, max(30.0, span / 0.5))
                time.sleep(2.0)
                hand.guard()
                k += 1
                done += time.time() - t0
                if k % 20 == 0:
                    s = hand.sample(n=2)
                    with logp.open("a") as f:
                        f.write(json.dumps({"t": time.time(), "cycles": k, "s": round(done), "temp_c": s["temp_c"],
                                            "current_ma": s["current_ma"]}) + "\n")
                    self.state.setdefault("exercise_s", {})[step["name"]] = done
                    self.save()
                    beat(f"exercise {k} moves, {done / 60:.1f} min")
                    if max(s["temp_c"]) >= hw.PAUSE_TEMP_C:
                        hand.cool_if_hot(self.log)
            hand.move(seq[0], 30.0)
        finally:
            hand.torque(False)
        self.log(f"{step['name']}: {k} moves, {done / 60:.1f} min")

    def rewrap(self, step: dict) -> None:
        """A reboot lost a motor's turn: recalibrate orca_core (its connect re-places the turn, the
        calibration a clean run), and every session not yet done is tracked with the new run."""
        if os.environ.get(paths.CONSOLE_ENV):     # orca-ui's hand run: no operation may take the hand meanwhile
            raise Abort("a motor lost its turn: recalibrate the hand, then Measure again")
        k = self.state.setdefault("rewraps", 0) + 1
        self.state["rewraps"] = k
        base = step.get("run") or self.spec["runs"]["B"]
        label = f"{base}w{k}"
        self.log(f"recalibrating after a lost turn -> {label}")
        self.calibrate({"run": label, "params": {"force_wrist": True} if hw.RESILIENT else {}})
        for st in self.spec["steps"]:
            if st["name"] in self.state["done"] or not st.get("session"):
                continue
            plan_path = Path(st["session"]) / "plan.json"
            if plan_path.exists():
                plan = json.loads(plan_path.read_text())
                plan["calibration"] = label
                plan_path.write_text(json.dumps(plan, indent=1))
            st["run"] = label
        (NIGHT / f"{self.tag}.json").write_text(json.dumps(self.spec, indent=1))
        self.save()

    def collect(self, step: dict) -> None:
        self.pose_held = False                       # the collection moves the hand
        s = Path(step["session"])
        until = self.deadline if step["name"].endswith("extra") else None
        plan = json.loads((s / "plan.json").read_text())
        if step.get("adaptive") and not plan.get("adapted") and not list((s / "configs").glob("*/meta.json")):
            from hand_study import adaptive
            try:
                st = adaptive.state(self.spec)
                cut = adaptive.prune(self.tag, plan, st) if st["joints"] else []
                plan["adapted"] = {"t": time.time(), "skipped": cut}
                (s / "plan.json").write_text(json.dumps(plan, indent=1))
                if cut:
                    js = sorted({c.split("-")[1] for c in cut if c.count("-") >= 2})
                    self.note(f"adaptive {step['name']}: {len(cut)} poses skipped, already well determined ({', '.join(js[:6])})")
            except Exception as e:
                self.log(f"adaptive pruning skipped: {e!r}")
        if until:
            left = int((until - time.time()) / 40)
            if left <= 0:
                self.log("no time left for the extra block")
                return
            collect.run(s, limit=left, log=self.log)
        else:
            collect.run(s, limit=step.get("limit"), log=self.log)
        self.log(f"{step['name']}: {len(list((s / 'configs').glob('*/meta.json')))}/{len(plan['configs'])} poses")

    def adaptive(self, step: dict) -> None:
        """D5: poses where the data so far say the model is weakest, and re-aimed failed poses."""
        from hand_study import adaptive
        s = Path(step["session"])
        plan = json.loads((s / "plan.json").read_text())
        if not plan["configs"]:
            st = adaptive.state(self.spec)
            b, made = adaptive.densify(self.tag, st, n_max=int(step.get("poses", 30)))
            plan.update(configs=b.out, skipped=b.skipped, adapted={"t": time.time(), "made": made})
            (s / "plan.json").write_text(json.dumps(plan, indent=1))
            top = "; ".join(m["why"] for m in made[:3])
            self.note(f"adaptive D5: {len(b.out)} poses from {st['n']} solved training poses; first: {top}")
        collect.run(s, limit=step.get("limit"), log=self.log)

    def free(self, step: dict) -> None:
        """The free experiment: protocol_dir/free_plan.json ({"why": ..., "configs": [...]}) written by
        Isha from the data, or after 10 min the automatic design (adaptive.free_design); the plan and its
        reason go to the Study feed before anything moves."""
        from hand_study import adaptive
        s = Path(step["session"])
        plan = json.loads((s / "plan.json").read_text())
        if not plan["configs"]:
            f = Path(self.spec["protocol_dir"]) / "free_plan.json"
            self.note("free experiment: waiting up to 10 min for a plan (protocol/free_plan.json), else the automatic design")
            t0 = time.time()
            while not f.exists() and time.time() - t0 < 600 and not step.get("limit"):
                beat("free experiment: waiting for a plan")
                time.sleep(10)
            if f.exists():
                fp = json.loads(f.read_text())
                configs, why = fp["configs"], fp["why"]
            else:
                res = Path(self.spec["protocol_dir"]) / "results.json"
                b, why = adaptive.free_design(self.spec, adaptive.state(self.spec), json.loads(res.read_text()) if res.exists() else None,
                                              n=int(step.get("poses", 40)))
                configs = b.out
            plan.update(configs=configs, why=why)
            (s / "plan.json").write_text(json.dumps(plan, indent=1))
            self.note(why)
        collect.run(s, limit=step.get("limit"), log=self.log)

    def slack(self, step: dict) -> None:
        from hand_study import slack
        from hand_study.hw import Camera
        slack.run(Path(step["session"]), Camera(), self.log, limit=step.get("limit"))
        self.note(f"{step['name']} done (deadzones are computed offline, Study tab)")

    def collision(self, step: dict) -> None:
        from hand_study import collision
        prs = json.loads(Path(self.spec["collision_pairs"]).read_text())
        if step.get("pairs"):
            prs = [p for p in prs if p["id"] in step["pairs"]]
        if step.get("limit"):
            prs = prs[: step["limit"]]
        self.note(f"collisions: {len(prs)} URDF contacts, moving motor at {collision.CAP_MA:.0f} mA, obstacle held")
        collision.run(Path(step["session"]), prs, reps=1 if step.get("limit") else collision.REPS, log=self.log)
        ids = {p["id"] for p in prs}
        res = [json.loads(f.read_text()) for f in Path(step["session"]).glob("configs/*/contact.json")]
        res = [r for r in res if r["pair"]["id"] in ids]
        n = sum(r["result"] == "contact" for r in res)
        bad = sum(r["result"] == "unexpected" for r in res)
        self.note(f"{step['name']} done: {n}/{len(res)} contacts inside the URDF window" + (f", {bad} unexpected stalls" if bad else ""))

    def revisit(self, step: dict) -> None:
        """Poses left out while a motor was dead: every collect session again (shot poses are skipped)."""
        if hw.DEAD:
            self.log(f"revisit: motors still dead {sorted(hw.DEAD)}")
        for st in self.spec["steps"]:
            if st["kind"] == "collect" and not st["name"].endswith("extra") and st["name"] in self.state["done"]:
                s = Path(st["session"])
                plan = json.loads((s / "plan.json").read_text())
                left = [c for c in plan["configs"] if not (s / "configs" / c["id"] / "meta.json").exists()
                        and not (s / "configs" / c["id"] / "skipped.json").exists()]
                if left:
                    self.log(f"revisit {st['name']}: {len(left)} poses")
                    collect.run(s, limit=st.get("limit"), log=self.log)

    def archive(self, step: dict) -> None:
        """The reference copy: photos, motor logs, calibrations, maps, configs, results (nothing moved)."""
        dest = Path(step["dest"])
        dest.mkdir(parents=True, exist_ok=True)
        for sp in self.spec["sessions"]:
            if Path(sp).exists():
                shutil.copytree(sp, dest / "sessions" / Path(sp).name, dirs_exist_ok=True)
        for f in NIGHT.glob(f"{self.tag}*"):
            if f.is_file():
                (dest / "night").mkdir(exist_ok=True)
                shutil.copy2(f, dest / "night" / f.name)
        for run in set(self.spec["runs"].values()):
            if (STUDY / f"calib_{run}").exists():
                shutil.copytree(STUDY / f"calib_{run}", dest / "calibrations" / f"calib_{run}", dirs_exist_ok=True)
        if Path(self.spec["protocol_dir"]).exists():
            shutil.copytree(self.spec["protocol_dir"], dest / "protocol", dirs_exist_ok=True)
        (dest / "configs").mkdir(exist_ok=True)
        for f in BENCH.glob("config*.yaml"):
            shutil.copy2(f, dest / "configs" / f.name)
        for f in (Path(self.spec["collision_pairs"]), STUDY / "advanced_seed.json"):
            if f.exists():
                shutil.copy2(f, dest / f.name)
        (dest / "README.txt").write_text(f"{self.spec.get('label', '')}: night {self.tag}, archived {time.strftime('%Y-%m-%d %H:%M')}.\n"
                                         "sessions/: photos + meta (motor positions, currents, temperatures) + solves; night/: spec, "
                                         "state, logs, faults, exercise/adaptive logs; calibrations/: orca_core's runs; configs/: "
                                         "the hand's config.yaml versions; protocol/: results.json, fit ablations, refit stops.\n")
        man = {}
        for sub in sorted(p for p in dest.iterdir() if p.is_dir()):
            fs = [f for f in sub.rglob("*") if f.is_file()]
            kinds = {}
            for f in fs:
                k = f.suffix or f.name
                kinds.setdefault(k, [0, 0])
                kinds[k][0] += 1
                kinds[k][1] += f.stat().st_size
            man[sub.name] = {"files": len(fs), "mb": round(sum(f.stat().st_size for f in fs) / 1e6, 1),
                             "by_type": {k: {"files": n, "mb": round(b / 1e6, 1)} for k, (n, b) in kinds.items()}}
        (dest / "manifest.json").write_text(json.dumps({"tag": self.tag, "label": self.spec.get("label"), "t": time.time(),
                                                        "total_gb": round(sum(v["mb"] for v in man.values()) / 1e3, 2),
                                                        "parts": man}, indent=1))
        self.log(f"archived to {dest}")
        self.note(f"archived everything as the reference ({self.spec.get('label', '')}) in {dest}")

    def derisk(self, step: dict) -> None:
        """Phase 0, while Clemens is awake: everything the night touches, once, quickly; then go/no-go
        in the Study feed and a pause until he confirms (10 min without problems: on)."""
        import cv2
        from hand_study import collision
        from hand_study.hw import Camera
        problems, done, warn = [], [], []
        d = Path(self.spec["protocol_dir"]) / "derisk"

        def retried(fn, what):
            """A motor fault in the derisk is recovered (that is part of the test) and the item retried once."""
            for k in (0, 1):
                try:
                    return fn()
                except MotorFault as e:
                    warn.append(f"{what}: {e} (recovered)")
                    recover(Hand(self.stream), e, f"derisk/{what}", self.log)
                    if k:
                        raise
        d.mkdir(parents=True, exist_ok=True)
        plate = Turntable()
        try:                                                        # the plate's full travel
            call("/visual-calibration/turntable/torque-off", {}, timeout=20)
            for a in (0.0, 315.0, 45.0):
                plate.move(a, self.log)
            plate.off()
            done.append("plate 0 -> 315 -> 45")
        except Exception as e:
            problems.append(f"plate: {e}")
        try:                                                        # the camera
            collect.lock_camera(self.log)
            img = Camera().grab()
            cv2.imwrite(str(d / "camera.jpg"), img)
            g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            h, w = g.shape
            sharp = float(cv2.Laplacian(g[h // 4: 3 * h // 4, w // 8: 5 * w // 8], cv2.CV_64F).var())
            done.append(f"camera {w}x{h}, sharpness {sharp:.0f}")
            if sharp < 20:
                problems.append(f"camera looks out of focus (sharpness {sharp:.0f})")
        except Exception as e:
            problems.append(f"camera: {e}")
        hand = Hand(self.stream)
        try:                                                        # extremes, wrist stops
            from hand_study.plan import Builder
            c = Builder().c
            rom = {j: ROM_OF(j) for j in collect_joints()}
            poses = {"open": {j: rom[j][0] + 5 for j in rom if j.endswith(("_mcp", "_pip", "_dip"))},
                     "fist": {j: rom[j][1] - 8 for j in rom if j.endswith(("_mcp", "_pip")) and not j.startswith("thumb")},
                     "spread": {j: (rom[j][0] + 5 if j.startswith(("index", "middle")) else rom[j][1] - 5) for j in rom if j.endswith("_abd") and not j.startswith("thumb")},
                     "wrist_lo": {"wrist": rom["wrist"][0] + 2}, "wrist_hi": {"wrist": rom["wrist"][1] - 2}}
            hand.torque(True)
            for name, q in poses.items():
                for f in (1.0, 0.8, 0.6):
                    qq = {j: v * f for j, v in q.items()}
                    if c.free(qq):
                        break
                else:
                    done.append(f"{name}: skipped (planner: not collision-free)")
                    continue

                def go(qq=qq):
                    if hand.target is None:
                        hand.torque(True)
                    hand.move(qq, 30.0)
                    time.sleep(1.0)
                    hand.guard()
                    hand.move({j: 0.0 for j in qq}, 30.0)
                retried(go, name)
            done.append(f"poses {', '.join(poses)}")
        except Exception as e:
            problems.append(f"hand poses: {e}")
        try:                                                        # one light contact
            prs = {p["id"]: p for p in json.loads(Path(self.spec["collision_pairs"]).read_text())}
            p = prs.get(step.get("pair")) or next(iter(prs.values()))
            from hand_study.mapping import LinearMap
            run = self.spec["runs"]["p"]
            L = LinearMap(STUDY / f"calib_{run}") if (STUDY / f"calib_{run}").exists() else None
            if L is None:
                done.append("contact: skipped (no calibration archived yet)")
            else:
                cap = collision.CAP_MA
                collision.CAP_MA = 150.0
                try:
                    def touch():
                        if hand.target is None:
                            hand.torque(True)
                        return collision.approach(hand, L, p, self.log)
                    r = retried(touch, "contact")
                finally:
                    collision.CAP_MA = cap
                (d / "contact.json").write_text(json.dumps({k: v for k, v in r.items()}, default=float))
                done.append(f"contact {p['id']}: {r['result']}" + (f" at {r['at']['est']:.1f}° (URDF {p['angle']:.1f}°)" if "at" in r else ""))
                if r["result"] == "unexpected":
                    problems.append(f"contact {p['id']} stalled outside its window: check the map before the collision phase")
        except Exception as e:
            problems.append(f"contact: {e}")
        try:                                                        # a fault on purpose: torque off behind the runner's back
            hand.torque(True)
            call("/torque/disable", {})
            try:
                hand.guard()
                problems.append("torque loss not detected by the guard")
            except hw.TorqueLost as e:
                self.ladder(e, step, 0)
                hand = Hand(self.stream)
                hand.torque(True)
                hand.move({}, 30.0)
                hand.guard()
                done.append("fault on purpose: torque loss detected, recovered, resumed")
        except Exception as e:
            problems.append(f"recovery test: {e}")
        finally:
            try:
                hand.torque(False)
            except Exception:
                pass
        try:                                                        # one pose end to end
            s = Path(step["session"])
            collect.run(s, log=self.log)
            t0 = time.time()
            e = s / "configs" / "zero" / "est.json"
            while not e.exists() and time.time() - t0 < 300:
                beat("derisk: waiting for the solve")
                time.sleep(5)
            if e.exists():
                est = json.loads(e.read_text())
                done.append(f"solve: {est['rms_px']:.1f} px in {est.get('solve_s')} s")
                if est["rms_px"] > 12:
                    problems.append(f"solve residual {est['rms_px']:.1f} px is high (rig/camera moved?)")
            else:
                problems.append("the derisk pose was not solved in 5 min (workers running?)")
        except Exception as e:
            problems.append(f"solve: {e}")
        try:
            import shutil as sh
            free = sh.disk_usage(Path.home()).free / 1e9
            proj = projected_gb(self.spec)
            done.append(f"disk {free:.0f} GB free, the night logs ~{proj:.1f} GB")
            if free < proj + hw.MIN_FREE_GB + 5:
                problems.append(f"disk: {free:.0f} GB free for ~{proj:.1f} GB of data")
        except Exception as e:
            problems.append(f"disk: {e}")
        verdict = "GO" if not problems else "NO-GO"
        (d / "result.json").write_text(json.dumps({"verdict": verdict, "done": done, "problems": problems, "recovered": warn}, indent=1))
        self.log(f"derisk {verdict}: {'; '.join(done)}" + (f" | problems: {'; '.join(problems)}" if problems else ""))
        if warn:
            done.append(f"recovered on the way: {'; '.join(warn)}")
        self.note(f"derisk {verdict}: " + ("; ".join(problems) if problems else "; ".join(done))
                  + (" -- Clemens, please reply 'go' in the feed (or fix and reply)" if problems else
                     " -- continuing in 10 min unless Clemens says 'stop'"))
        self.wait_for_go(bool(problems), limit=bool(step.get("limit")))

    def wait_for_go(self, problems: bool, limit: bool = False) -> None:
        """Clemens' reply in the feed: 'go'/'ok' goes on, 'stop'/'wait' holds; without problems 10 min of
        silence also goes on; with problems reminders every 10 min, then on after 45 min (the night never stops)."""
        import re
        import urllib.request
        url = hw.UI + f"/visual-calibration/study/notes/{self.tag}"
        t0, hold = time.time(), False
        last_remind = t0
        while True:
            if limit:
                return
            try:
                notes = json.load(urllib.request.urlopen(url, timeout=5))
            except Exception:
                notes = []
            mine = [n for n in notes if n.get("t", 0) > t0 and n.get("who") not in ("runner", "isha")]
            for n in mine:
                txt = n.get("text", "").lower()
                if re.search(r"\b(stop|wait|halt|hold)\b", txt):
                    hold = True
                if re.search(r"\b(go|ok|okay|confirm|confirmed|weiter|passt|continue)\b", txt):
                    self.log(f"derisk: {n.get('who')} says {n.get('text')!r}: going on")
                    return
            waited = time.time() - t0
            if not hold and not problems and waited > 600:
                self.note("derisk: no reply in 10 min and no problems: going on")
                return
            if waited > 2700 and not hold:
                self.note("derisk: no reply in 45 min: going on (the night never stops)")
                return
            if time.time() - last_remind > 600:
                last_remind = time.time()
                self.note("derisk: still waiting for a 'go' in the feed")
            beat("derisk: waiting for go")
            time.sleep(10)

    def wear(self, step: dict) -> None:
        prog = self.spec["wear"][step["programme"]]
        hand = Hand(self.stream)
        logp = NIGHT / f"{self.tag}-{step['name']}.jsonl"
        fn = wear.cycle if step["programme"] == "cycle" else wear.loaded
        n = fn(hand, prog, step["minutes"], logp, self.log)
        self.log(f"{step['name']}: {n} moves in {step['minutes']} min")

    def closedloop(self, step: dict) -> None:
        """The validation set commanded through the new hard stops: fit them on the dense block,
        write proposed/config.yaml (+ diff), and command each pose so the motor goes where
        orca_core with that config (after its calibration, this run's motor limits) would send it."""
        from hand_study import hardstops
        dense = Path(self.spec.get("dense_session") or
                     next(x["session"] for x in self.spec["steps"] if x["name"].endswith("dense")))
        t0 = time.time()
        while time.time() - t0 < 1800:
            n_meta = len(list((dense / "configs").glob("*/meta.json")))
            n_est = len(list((dense / "configs").glob("*/est.json")))
            if n_est >= 0.95 * n_meta:
                break
            beat("waiting for solves")
            time.sleep(30)
        res = hardstops.main([dense], self.spec["runs"]["A"])
        self.log(f"new hard stops ({res['n']} poses): {len(res['diff'])} numbers changed")
        s = Path(step["session"])
        plan = json.loads((s / "plan.json").read_text())
        if not plan.get("emulated"):
            new = hardstops.Linear(step["run"], {j: v["new"] for j, v in res["stops"].items()})
            old = hardstops.Linear(step["run"])
            for c in plan["configs"]:
                c["q_wanted"] = dict(c["q"])
                c["q"] = {j: round(old.joint(j, new.motor(j, min(max(v, new.rom[j][0]), new.rom[j][1]))), 2)
                          for j, v in c["q"].items()}
                c["via"] = [{j: round(old.joint(j, new.motor(j, min(max(v, new.rom[j][0]), new.rom[j][1]))), 2)
                             for j, v in via.items()} for via in c.get("via") or []]
            plan.update(emulated=True, new_stops={j: v["new"] for j, v in res["stops"].items()})
            (s / "plan.json").write_text(json.dumps(plan, indent=1))
        self.collect(step)

    def kapandji(self, step: dict) -> None:
        """Thumb tip to each fingertip (touch_poses.json) under three maps: the old config, the
        new hard stops (emulated as in closedloop) and the LUT (inverse). Reached slowly through
        the same via poses, tactile zeroed with the hand open, torque off after each pose."""
        from hand_study import hardstops
        from hand_study.configs import REST
        s = Path(step["session"])
        plan = json.loads((s / "plan.json").read_text())
        if not plan.get("built"):
            hs = STUDY / "proposed" / "hardstops.json"
            if not hs.exists():
                dense = Path(self.spec.get("dense_session") or
                             next(x["session"] for x in self.spec["steps"] if x["name"].endswith("dense")))
                hardstops.main([dense], self.spec["runs"]["A"])
            stops = json.loads(hs.read_text())["stops"]
            new = hardstops.Linear(step["run"], {j: v["new"] for j, v in stops.items()})
            old = hardstops.Linear(step["run"])
            maps = {"old": lambda q: dict(q),
                    "new": lambda q: {j: round(old.joint(j, new.motor(j, min(max(v, new.rom[j][0]), new.rom[j][1]))), 2)
                                      for j, v in q.items()}}
            try:
                from hand_study import lut as lutmod
                lutmod.main()
                L = lutmod.Lut.load()
                maps["lut"] = lambda q: {j: round(v, 2) for j, v in L.inverse(q).items()}
            except (Exception, SystemExit) as e:
                self.log(f"kapandji: no LUT ({e!r}), old and new maps only")
            touch = json.loads((STUDY / "touch_poses.json").read_text())
            configs = []
            for f, t in touch.items():
                for name, fn in maps.items():
                    cmd = fn(t["q"])
                    configs.append({"id": f"kap-{f}-{name}", "q": cmd, "q_wanted": t["q"], "kind": "kapandji",
                                    "finger": f, "map": name, "speed": 5.0,
                                    "via": [dict(REST), {j: round(0.8 * v, 2) for j, v in cmd.items()}]})
            plan.update(configs=configs, built=True, torque_off_each=True, tactile=True)
            (s / "plan.json").write_text(json.dumps(plan, indent=1))
        hand = Hand(self.stream)
        hand.torque(True)
        try:
            hand.move(dict(REST))
            time.sleep(1.0)
            call("/tactile/zero", {})
        finally:
            hand.torque(False)
        self.collect(step)

    def sac(self, step: dict) -> None:
        """Super Advanced Calibration: only after a complete main study with a good hard-stop fit.
        Touch contacts (sac.py), the stops refitted with them (sac_fit.py), then the Kapandji
        poses once more under the SAC stops."""
        from hand_study import hardstops, sac, sac_fit
        from hand_study.configs import REST
        main = [x["name"] for x in self.spec["steps"] if x["kind"] not in ("sac",) and not x["name"].endswith("extra")]
        missing = [n for n in main if n not in self.state["done"]]
        hs = STUDY / "proposed" / "hardstops.json"
        good = hs.exists() and (lambda r: r["b_new_stops"]["all"]["rms"] < r["a_old"]["all"]["rms"])(
            json.loads(hs.read_text())["train"])
        if missing or not good:
            self.log(f"SAC skipped: missing {missing}, hard-stop fit good: {good}")
            return
        s = Path(step["session"])
        hand = Hand(self.stream)
        if not (s / "contacts.jsonl").exists():
            sac.CONTACTS_PER_PAIR = step.get("per_pair", sac.CONTACTS_PER_PAIR)
            n = sac.run(s, hand, self.log, fingers=step.get("fingers"))
            self.log(f"SAC: {n} contacts")
        dense = Path(self.spec.get("dense_session") or
                     next(x["session"] for x in self.spec["steps"] if x["name"].endswith("dense")))
        try:
            fit = sac_fit.main([dense], s, self.spec["runs"]["A"], step["run"])
        except (Exception, SystemExit) as e:
            self.log(f"SAC fit failed: {e!r}")
            return
        self.log(f"SAC fit: gaps {fit['gap_before_mm']} -> {fit['gap_after_mm']} mm")
        kap = next(x for x in self.spec["steps"] if x["kind"] == "kapandji")
        ks = Path(kap["session"])
        plan = json.loads((ks / "plan.json").read_text())
        if not any(c.get("map") == "sac" for c in plan["configs"]):
            new = hardstops.Linear(step["run"], {j: v["sac"] for j, v in fit["stops"].items()})
            old = hardstops.Linear(step["run"])
            touch = json.loads((STUDY / "touch_poses.json").read_text())
            for f, t in touch.items():
                cmd = {j: round(old.joint(j, new.motor(j, min(max(v, new.rom[j][0]), new.rom[j][1]))), 2)
                       for j, v in t["q"].items()}
                plan["configs"].append({"id": f"kap-{f}-sac", "q": cmd, "q_wanted": t["q"], "kind": "kapandji",
                                        "finger": f, "map": "sac", "speed": 5.0,
                                        "via": [dict(REST), {j: round(0.8 * v, 2) for j, v in cmd.items()}]})
            (ks / "plan.json").write_text(json.dumps(plan, indent=1))
        hand.torque(True)
        try:
            hand.move(dict(REST))
            time.sleep(1.0)
            call("/tactile/zero", {})
        finally:
            hand.torque(False)
        self.collect({**kap, "name": "N11-kapandji-sac"})

    def workers(self) -> list[subprocess.Popen]:
        env_py = sys.executable
        cmd = [env_py, "-m", "hand_study.worker", *self.spec["sessions"], "--follow"]
        out = []
        for i in range(WORKERS):
            f = (NIGHT / f"{self.tag}-worker{i}.log").open("a")
            out.append(subprocess.Popen(cmd, stdout=f, stderr=subprocess.STDOUT, cwd=Path(__file__).parents[1]))
        return out

    def run(self, dry: bool = False) -> None:
        self.log(f"night {self.tag}: {len(self.spec['steps'])} steps, deadline {time.strftime('%H:%M', time.localtime(self.deadline))}")
        if dry:
            for st in self.spec["steps"]:
                self.log(f"  {st['name']:16s} {'done' if st['name'] in self.state['done'] else 'todo'}")
            return
        self.save(state="running", pid=__import__("os").getpid(), mount_stop=None)   # a resume: no stale stop
        self.stream = Stream()
        self.telemetry = hw.Telemetry(NIGHT / f"{self.tag}-telemetry") if self.spec.get("mode") == "protocol" else None
        self.buswatch = hw.BusWatch(self.log)
        try:
            if Turntable().state().get("busy"):
                raise Abort("the turntable is busy")
            for st in self.spec["steps"]:
                if st["name"] in self.state["done"]:
                    continue
                self.deferred_mount(wait=False)      # a remote run's mount, checked once the Mac solved it
                late = time.time() > self.deadline and not st["name"].startswith("N09")
                if late and self.spec.get("mode") == "protocol":
                    late = st.get("minutes") is None        # a protocol runs every phase; only the filler waits
                if late:
                    self.log(f"deadline reached before {st['name']}")
                    self.save(cut_short=st["name"])
                    break
                retries = int(self.spec.get("retries", 8)) if hw.RESILIENT else RETRIES
                failed = None
                for attempt in range(retries + 1):
                    if attempt == 0:
                        self.save(step=st["name"], step_t0=time.time())
                    if getattr(self, "mount_due", False) and st["kind"] == "collect":
                        try:
                            self.mount_check(st["run"])
                        except Exception as x:
                            self.log(f"mount check failed: {x!r}")
                            self.mount_due = False
                    self.log(f"-> {st['name']}" + (f" (attempt {attempt + 1})" if attempt else ""))
                    self.note(f"{'started' if not attempt else f'retrying (attempt {attempt + 1})'} {self.step_line(st)}")
                    t0 = time.time()
                    failed = None
                    try:
                        getattr(self, st["kind"])(st)
                        break
                    except Abort as e:
                        if not hw.RESILIENT or isinstance(e, (hw.Safety, MountStop)):
                            raise
                        failed = e
                        self.state["errors"].append({"step": st["name"], "error": repr(e), "t": time.time()})
                        self.log(f"stop-worthy in a normal night, recovered here: {e!r}")
                        try:
                            self.ladder(e, st, attempt)
                        except hw.Safety:
                            raise
                        except Exception as x:
                            self.log(f"ladder failed: {x!r}")
                    except Wrapped as e:
                        failed = e
                        hw.suspect_hand(f"a motor lost its turn in {st['name']}")
                        self.safe_off()
                        self.state["errors"].append({"step": st["name"], "error": repr(e), "t": time.time()})
                        self.rewrap(st)
                    except MotorFault as e:
                        failed = e
                        hw.suspect_hand(f"a motor fault in {st['name']}: {e}")
                        try:
                            recover(Hand(self.stream), e, st["name"], self.log)
                        except Wrapped as w:
                            self.safe_off()
                            self.state["errors"].append({"step": st["name"], "error": repr(w), "t": time.time()})
                            self.rewrap(st)
                        except hw.Safety:
                            raise
                        except Exception as x:
                            if not hw.RESILIENT:
                                raise
                            self.ladder(x, st, attempt)
                        self.state["errors"].append({"step": st["name"], "error": repr(e), "t": time.time()})
                    except Exception as e:
                        failed = e
                        self.safe_off()
                        self.state["errors"].append({"step": st["name"], "error": repr(e), "t": time.time()})
                        self.log(f"error in {st['name']}: {e!r}\n{traceback.format_exc()}")
                        if hw.RESILIENT:
                            try:
                                self.ladder(e, st, attempt)
                            except hw.Safety:
                                raise
                            except Exception as x:
                                self.log(f"ladder failed: {x!r}")
                        elif "turntable" in repr(e):
                            self.reconnect_plate()
                        wait = min(60 * 2 ** attempt, 600) if hw.RESILIENT else 60
                        for _ in range(int(wait / 10)):
                            beat("retry wait")
                            time.sleep(10)
                    finally:
                        self.safe_off()
                if failed is not None:
                    if not hw.RESILIENT:
                        raise Abort(f"{st['name']}: {failed!r} kept coming") from failed
                    self.log(f"{st['name']} FAILED after {retries + 1} attempts ({failed!r}); the night goes on")
                    self.note(f"{st['name']} FAILED after {retries + 1} attempts ({str(failed)[:120]}); the night goes on")
                else:
                    self.note(f"done {self.step_line(st)} in {(time.time() - t0) / 60:.0f} min")
                self.state["done"][st["name"]] = {"t0": t0, "t1": time.time(), **({"failed": repr(failed)} if failed else {})}
                self.save()
            self.save(state="done")
            self.progress_end()
            if self.state.get("torque_off"):
                self.log(f"WARNING: the torque went off during the run ({self.state['torque_off'].get('why')}, during "
                         f"{self.state['torque_off'].get('during')}): the hand was not moved after it; the run's "
                         "fits are done")
            if self.state.get("plate_pauses"):
                ps = self.state["plate_pauses"]
                where = ", ".join(f"{p.get('target')}°" for p in ps)
                self.log(f"WARNING: the plate stopped short {len(ps)} time{'s' if len(ps) > 1 else ''}: the run paused "
                         f"for the operator {sum(float(p.get('paused_s') or 0) for p in ps) / 60:.0f} min in all "
                         f"(targets {where})")
            self.log("night done")
        except MountStop as e:
            # The operator's text as it is (no repr), and the facts beside it (run_hand.mount_stop).
            self.save(state="aborted", error=str(e), mount_stop=e.record)
            self.log(f"ABORTED at the mount gate: {e}")
            self.fail_pose(e)
            raise
        except BaseException as e:
            self.save(state="aborted", error=repr(e), mount_stop=None)
            self.log(f"ABORTED: {e!r}")
            self.fail_pose(e)
            raise
        finally:
            self.safe_off()
            self.stream.close()
            if getattr(self, "telemetry", None):
                self.telemetry.close()
            if getattr(self, "buswatch", None):
                self.buswatch.close()
            self.log("torque off (hand + plate)")


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("tag")
    p.add_argument("--hours", type=float, default=8.0)
    p.add_argument("--dry", action="store_true")
    p.add_argument("--workers", action="store_true", help="also start the solve workers")
    p.add_argument("--end-pose", choices=["rock"], help="the run has ended: pose the hand at this stage, then go")
    a = p.parse_args()
    n = Night(a.tag, a.hours)
    if a.end_pose:
        n.end_pose(a.end_pose)
        raise SystemExit(0)
    procs = n.workers() if a.workers and not a.dry else []
    n.run(a.dry)
