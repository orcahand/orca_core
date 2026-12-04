"""The rig through orca-ui: hand (REST + its websocket), turntable, camera."""

from __future__ import annotations

import json
import os
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np

# orca-ui sets ORCA_UI to its URL for a run's processes; setup_rig.sh and the doctor take ORCA_UI as the orca_ui
# checkout, so a path there means the default console.
_NAMED = os.environ.get("ORCA_UI", "")
UI = (_NAMED if _NAMED.startswith(("http://", "https://")) else "http://127.0.0.1:5001").rstrip("/") + "/api"
WS = UI.replace("http", "ws", 1)[:-4] + "/ws"
TT = "/visual-calibration/turntable"
RAMP_DEG_S = 30.0
RAMP_HZ = 20.0
MAX_TEMP_C = 55.0
PAUSE_TEMP_C = 60.0          # night guard: cool down (torque off) above this
ABORT_TEMP_C = 65.0          # abort the night (motors shut down at 70, wrist 80)
MIN_FREE_GB = 8.0
HEARTBEAT = None             # set by the night runner: a file touched on every step


class Abort(RuntimeError):
    """A safety stop: never retried (e-stop, overheating, disk full, a motor that does not recover)."""


class Safety(Abort):
    """The only stop of a resilient night: smoke-level heat after cooling, or the hand and plate moving together."""


class TorqueLost(RuntimeError):
    """The torque went off behind the runner's back: a resilient night recovers and resumes."""


class BusStuck(RuntimeError):
    """orca-ui's bus is stuck ("Port is in use", sync reads failing) for longer than BUS_STUCK_S:
    telemetry is stale. The ladder reconnects the hand, else restarts orca-ui."""


class Wrapped(RuntimeError):
    """A reboot moved a motor's reading by a whole turn (its position was past a turn boundary,
    so the Dynamixel lost its turn count): every command in that frame drives the joint into
    its stop. Not retried: the runner reconnects/recalibrates the hand first (night.py)."""

    def __init__(self, msg: str, ids: list[int]):
        super().__init__(msg)
        self.ids = ids


TURN = 2 * 3.141592653589793
WRAP_RAD = 3.0         # a reading that jumps this much across a reboot lost a turn


class MotorFault(RuntimeError):
    """A motor hardware error (overload, ...) or a joint stuck far from its target under load:
    recovered by a reboot (recover()), the pose retried once, then skipped."""

    def __init__(self, msg: str, motors: list[dict]):
        super().__init__(msg)
        self.motors = motors


class Hot(MotorFault):
    """A motor at ABORT_TEMP_C in a resilient night: torque off, cool to COOL_TO_C, the pose retried."""


SUSPECT_ERRORS = (MotorFault, Wrapped, BusStuck, TorqueLost)

TRACK_DEG = 12.0             # a joint this far from its target ...
TRACK_MA = float(os.environ.get("STUDY_TRACK_MA", 400.0))  # ... while its motor pulls this hard is stuck
MOTORS = os.environ.get("STUDY_MOTORS", "dynamixel")      # "feetech": no reboot, no turn to lose
RESILIENT = False            # night spec "resilient": cool and resume instead of aborting on heat
COOL_TO_C = 45.0
SAFETY_C = 70.0              # still this hot after cooling: the night's only thermal stop
DEAD: dict[str, dict] = {}   # joint -> {"id", "since", "tried"}: a motor the whole ladder could not bring back
DEAD_RETRY_S = 900.0
HAND_SETTLE_S = 0.6
HAND_MOVED = [0.0]           # the last hand target's time, and until when the plate may still be moving:
PLATE_MOVING = [0.0]         # the hand and the plate never move together (a breach is the other hard stop)
BUS_STUCK_S = 10.0
BUS_STUCK = [0.0]            # since when orca-ui's log has been reporting a stuck bus (0: healthy)
FAULT_WINDOW_S = 600.0
FAULT_LIMIT = 3              # more faults than this per motor in the window: back off

# A plate target it cannot reach (a cable pulling it short, 2026-11-28: 20 min of silent retries at 180°).
STUCK_AFTER = 2              # failed attempts at one target (the step ladder's and the step retries' together)
STUCK_HOLD_S = 600.0         # a pause holds the hand and the plate (torque on) this long, then lets go
STUCK_WAIT_S = 7200.0        # nobody answered a pause this long: the run stops (Abort)
STUCK_POLL_S = 1.0           # how often a pause looks for the operator's answer
STUCK_RENEW_S = 8.0          # a held plate's move again this often (orca-ui's hold lease: 20 s)
REACH = ("blocked", "did not get below", "missed the stop")   # a move's error that says the plate fell short
PLATE_MISSES: dict[float, int] = {}   # plate target -> failed attempts since it was last reached or tried again
PAUSE: "Pause | None" = None          # set by the night runner under the console: a stuck plate asks the operator


# The torque turned off by someone else during the run (the operator's torque off, an E-STOP, a
# 409 "torque is disabled" while the run held the hand, orca-ui refusing the run's own enable):
# latched for the rest of the run. Nothing the run does on its own turns it on again (Hand.torque
# raises Abort); what moves the hand stops with that, what does not (the solves, the fits) goes on.
# Only the operator brings it back: Enable or Try again on the console, then a new run.
TORQUE_LATCH: list = [None]          # [None] or [{"why", "at"}]
BY_RUN = {"by": "run"}               # the run's own torque calls, told apart from the operator's by orca-ui
OPERATOR_OFF = "turned off by the operator"   # orca-ui's refusal of the run's enable (its torque latch)
TORQUE_DISABLED = "torque is disabled"        # orca-ui's refusal of a target with the torque off


# A motor problem during the run (a fault recovered or not, a lost turn, a stuck joint, a stuck bus):
# the hand's frame or state is no longer trusted, so no end pose moves it (night.Night.fail_pose,
# end_pose); kept in the run's state as `hand_suspect`.
HAND_SUSPECT: list = [None]          # [None] or [{"why", "at"}]; the exceptions that make it: SUSPECT_ERRORS
ON_SUSPECT: list = [None]            # the night's: kept in its state file at once (a Stop is a SIGKILL)


def suspect_hand(why: str) -> None:
    """A motor problem in the run: the hand gets no end pose (the first reason kept), and the run's
    state file says so at once (ON_SUSPECT), before the recovery goes on."""
    if HAND_SUSPECT[0] is not None:
        return
    HAND_SUSPECT[0] = {"why": str(why)[:300], "at": time.time()}
    if ON_SUSPECT[0] is not None:
        try:
            ON_SUSPECT[0]()
        except Exception as e:                  # the faults file still says it (Night.end_pose)
            print(f"hand suspect: the state was not saved ({e!r})", flush=True)


def suspect_cause(e: BaseException | None) -> BaseException | None:
    """The motor problem in `e` or what it was raised from or during (an Abort from a MotorFault that
    kept coming, the console's Abort for a lost turn), or None."""
    seen = set()
    while e is not None and id(e) not in seen:
        if isinstance(e, SUSPECT_ERRORS):
            return e
        seen.add(id(e))
        e = e.__cause__ or e.__context__
    return None


def latch_torque(why: str) -> None:
    """The torque went off not by the run: kept off for the rest of the run (the first reason kept)."""
    if TORQUE_LATCH[0] is None:
        TORQUE_LATCH[0] = {"why": str(why)[:300], "at": time.time()}


def torque_latched() -> dict | None:
    return TORQUE_LATCH[0]


def latch_message() -> str:
    lat = TORQUE_LATCH[0] or {}
    when = time.strftime("%H:%M:%S", time.localtime(lat["at"])) if lat.get("at") else "?"
    return (f"torque went off during the run at {when} ({lat.get('why')}): the run does not turn it on again; "
            "what moves the hand stops here. Turn the torque on yourself (Enable) and start again")


def _detail(e: BaseException) -> str:
    """An orca-ui refusal's own words (its JSON "detail"), else the error's text."""
    text = str(e)
    try:
        return str(json.loads(text.split(": ", 1)[1].split(" ", 1)[1])["detail"])
    except (IndexError, ValueError, KeyError, TypeError):
        return text


def _deg(a) -> str:
    return "an unknown angle" if a is None else f"{float(a):.1f}°"


class Reshoot(RuntimeError):
    """A pause let go of the hand (its time limit, the heat rules): the operator's Try again takes the
    pose again from its start (hand_study.collect), its photos so far dropped."""


class Pause:
    """The operator's channel for a stuck plate, under the console's hand run (night.py wires it): the
    run writes night/<tag>.paused.json (what is stuck, where, how often tried; run_hand.progress shows
    it), the console's Try again writes night/<tag>.resume.json with that pause's id
    (run_hand.resume); its Stop kills the run as always. `on_end(event)`: a pause ended (the run's
    summary and deadline, night.py); `on_start(event)`: one began (recorded at once: a Stop kills
    the run before any end)."""

    PAUSED, RESUME = ".paused.json", ".resume.json"

    def __init__(self, folder: Path, tag: str, on_end=None, on_start=None):
        self.paused, self.resume = folder / f"{tag}{self.PAUSED}", folder / f"{tag}{self.RESUME}"
        self.on_end, self.on_start = on_end, on_start
        self.clear()                               # a resumed run: nothing left from its last process

    def show(self, ev: dict) -> None:
        tmp = self.paused.with_suffix(".tmp")
        tmp.write_text(json.dumps(ev, indent=1))
        tmp.replace(self.paused)

    def answered(self, pid: str) -> bool:
        try:
            return json.loads(self.resume.read_text()).get("id") == pid
        except (OSError, ValueError, AttributeError):
            return False

    def clear(self) -> None:
        for f in (self.paused, self.resume):
            f.unlink(missing_ok=True)


class FaultLog:
    """Every motor fault, with time, motor, pose, temperature and load (night/<tag>-faults.jsonl)."""

    def __init__(self, path: Path | None = None):
        self.path, self.events, self.banned = path, [], set()

    def add(self, ev: dict) -> None:
        self.events.append(ev)
        if self.path is not None:
            with self.path.open("a") as f:
                f.write(json.dumps(ev) + "\n")
        n = sum(1 for e in self.events if e["joint"] == ev["joint"] and ev["t"] - e["t"] <= FAULT_WINDOW_S)
        if n > FAULT_LIMIT:
            self.banned.add(ev["joint"])


FAULTS = FaultLog()


def recover(hand: "Hand", fault: MotorFault, where: str, log=print) -> None:
    """Torque off, reboot the faulted motors (Dynamixel reboot via orca-ui), check they are back."""
    suspect_hand(f"a motor fault at {where}: {fault}")
    for m in fault.motors:
        FAULTS.add({"t": time.time(), "where": where, "why": str(fault), **m})
    fault.motors = [m for m in fault.motors if m.get("joint") not in DEAD]
    if not fault.motors:
        return
    if isinstance(fault, Hot):
        log(f"HOT at {where}: {fault}; torque off, cooling to {COOL_TO_C:.0f} °C")
        hand.torque(False)
        t0 = time.time()
        while hand.hottest() > COOL_TO_C:
            if time.time() - t0 > 3600:
                if hand.hottest() >= SAFETY_C:
                    raise Safety(f"SAFETY: still {hand.hottest():.0f} °C after an hour of cooling")
                log(f"still {hand.hottest():.0f} °C after an hour of cooling: going on (below {SAFETY_C:.0f} °C)")
                break
            beat("cooling")
            time.sleep(10)
        log(f"cooled to {hand.hottest():.0f} °C after {time.time() - t0:.0f} s")
        return
    if MOTORS == "feetech":
        return recover_feetech(hand, fault, where, log)
    log(f"MOTOR FAULT at {where}: {fault}; torque off, reboot {[m['joint'] for m in fault.motors]}")
    try:
        hand.torque(False)
    except Exception as e:
        log(f"torque off failed: {e}")
    ids = sorted({m["id"] for m in fault.motors})
    before = {x["id"]: float(x["position"]) for x in hand.motors()["motors"]}
    past = [i for i in ids if not 0.0 <= before.get(i, 1.0) < TURN]
    if past:
        log(f"motors {past} sit past a turn boundary {[round(before[i], 3) for i in past]}: "
            "the reboot will lose the turn, recalibrating after it")
    for attempt in range(6 if RESILIENT else 3):
        if attempt == 3:
            log(f"motors {ids} still in error after 3 reboots: torque off, 2 min rest, 3 more")
            hand.torque(False)
            for _ in range(12):
                beat("resting before more reboots")
                time.sleep(10)
        for i in ids:
            try:
                call(f"/motors/{i}/reboot", {}, timeout=30)
            except Exception as e:
                log(f"reboot motor {i}: {e}")
        time.sleep(1.5)
        now = hand.motors()["motors"]
        wrapped = sorted({x["id"] for x in now if x["id"] in before and abs(float(x["position"]) - before[x["id"]]) > WRAP_RAD}
                         | set(past))
        if wrapped:
            hand.torque(False)
            for i in wrapped:
                FAULTS.add({"t": time.time(), "where": where, "why": "reboot lost a turn", "id": i,
                            "joint": next((x["joint"] for x in now if x["id"] == i), None),
                            "before": before.get(i), "after": next((x["position"] for x in now if x["id"] == i), None)})
            log(f"WRAP: motors {wrapped} lost a turn in the reboot ({ {i: round(before[i], 3) for i in wrapped} } -> "
                f"{ {x['id']: round(float(x['position']), 3) for x in now if x['id'] in wrapped} })")
            raise Wrapped(f"motors {wrapped} lost a turn in the reboot", wrapped)
        left = [x["id"] for x in now if x["hw_error"]]
        if not left:
            log(f"motors {ids} back (attempt {attempt + 1})")
            beat("recovered")
            return
        ids = left
    if RESILIENT:
        joints = {x["id"]: x["joint"] for x in now}
        for i in ids:
            DEAD[joints.get(i) or str(i)] = {"id": i, "since": time.time(), "tried": time.time()}
        log(f"DEAD: motors {ids} ({[joints.get(i) for i in ids]}) still in error after 6 reboots: skipping the poses "
            f"that need them, retrying every {DEAD_RETRY_S / 60:.0f} min")
        return
    raise Abort(f"motors {ids} still in error after 3 reboots")


def retry_dead(hand: "Hand", log=print) -> None:
    """Every DEAD_RETRY_S: torque off, reboot the dead motors, back in if their error cleared."""
    due = [j for j, d in DEAD.items() if time.time() - d["tried"] > DEAD_RETRY_S]
    if not due:
        return
    held = hand.target is not None
    hand.torque(False)
    for j in due:
        DEAD[j]["tried"] = time.time()
        try:
            call(f"/motors/{DEAD[j]['id']}/reboot", {}, timeout=30)
        except Exception as e:
            log(f"dead motor {j}: reboot failed: {e}")
    time.sleep(1.5)
    m = {x["joint"]: x for x in hand.motors()["motors"]}
    for j in due:
        if j in m and not m[j]["hw_error"]:
            d = DEAD.pop(j)
            log(f"motors {j} back after {time.time() - d['since']:.0f} s dead")
        else:
            log(f"dead motor {j} still in error, next try in {DEAD_RETRY_S / 60:.0f} min")
    if held:
        hand.torque(True)


def recover_feetech(hand: "Hand", fault: MotorFault, where: str, log=print) -> None:
    """Feetech: no reboot. Torque off clears an overload; wait until the motors report no error
    and have not jumped (a jump means the reading is wrong: recalibrate, as for a lost turn)."""
    suspect_hand(f"a motor fault at {where}: {fault}")
    log(f"MOTOR FAULT at {where}: {fault}; torque off, no reboot (Feetech) {[m['joint'] for m in fault.motors]}")
    try:
        hand.torque(False)
    except Exception as e:
        log(f"torque off failed: {e}")
    ids = sorted({m["id"] for m in fault.motors})
    before = {m["id"]: float(m["position"]) for m in fault.motors}
    for attempt in range(6):
        time.sleep(2.0 + 3.0 * attempt)
        now = hand.motors()["motors"]
        jumped = [x["id"] for x in now if x["id"] in before and abs(float(x["position"]) - before[x["id"]]) > WRAP_RAD]
        if jumped:
            raise Wrapped(f"motors {jumped} jumped by more than {WRAP_RAD} rad with the torque off", jumped)
        left = [x["id"] for x in now if x["hw_error"]]
        if not left:
            log(f"motors {ids} clear after {attempt + 1} checks")
            beat("recovered")
            return
        beat("waiting for the motor error to clear")
    if RESILIENT:
        for x in hand.motors()["motors"]:
            if x["id"] in left:
                DEAD[x["joint"]] = {"id": x["id"], "since": time.time(), "tried": time.time()}
        log(f"DEAD: motors {left} still in error with the torque off: skipping the poses that need them")
        return
    raise Abort(f"motors {left} still in error with the torque off")


def beat(note: str = "") -> None:
    if HEARTBEAT is not None:
        tmp = HEARTBEAT.with_suffix(".tmp")
        tmp.write_text(json.dumps({"t": time.time(), "note": note}))
        tmp.replace(HEARTBEAT)


class ApiError(RuntimeError):
    pass


def call(path: str, body: dict | None = None, timeout: float = 120.0):
    if path in ("/torque/enable", "/torque/disable") and body is not None:
        body = {**body, **BY_RUN}               # the run's own: orca-ui latches only the operator's
    req = urllib.request.Request(UI + path, data=None if body is None else json.dumps(body).encode(),
                                 headers={"Content-Type": "application/json"},
                                 method="GET" if body is None else "POST")
    try:
        return json.load(urllib.request.urlopen(req, timeout=timeout))
    except urllib.error.HTTPError as e:
        msg = f"{path}: {e.code} {e.read().decode()}"
        if e.code == 409 and OPERATOR_OFF in msg:
            latch_torque(f"the operator turned it off: {_detail(ApiError(msg))}")
            raise Abort(msg) from None          # orca-ui refuses the run's enable: never retried
        if path == "/joints/target" and e.code == 409 and not RESILIENT:
            if TORQUE_DISABLED in msg:
                latch_torque("a target was refused: torque is disabled (the operator's torque off or E-STOP)")
            raise Abort(msg) from None          # torque gone or control taken: stop, never retry
        raise ApiError(msg) from None


def fetch(path: str, timeout: float = 60.0) -> bytes:
    """A GET's raw body (an image)."""
    try:
        with urllib.request.urlopen(UI + path, timeout=timeout) as r:
            return r.read()
    except urllib.error.HTTPError as e:
        raise ApiError(f"{path}: {e.code} {e.read().decode()}") from None


class Telemetry:
    """The whole night at full rate, for reuse: every websocket message of orca-ui's motor telemetry,
    joint estimate and target, status and control state (no extra bus traffic), and the turntable's
    state at 2 Hz; gzip JSON lines, one file per hour (night/<tag>-telemetry/<YYYYmmdd-HH>.jsonl.gz)."""

    TOPICS = ["motors.telemetry", "joints.estimate", "joints.target", "status", "control.state"]

    def __init__(self, out: Path):
        self.out = out
        out.mkdir(parents=True, exist_ok=True)
        self.buf: list[str] = []
        self.lock = threading.Lock()
        self._stop = threading.Event()
        self.n = 0
        for f in (self._ws, self._plate, self._flush):
            threading.Thread(target=f, daemon=True).start()

    def _add(self, kind: str, data) -> None:
        with self.lock:
            self.buf.append(json.dumps({"t": round(time.time(), 4), "k": kind, "d": data}, separators=(",", ":")))
            self.n += 1

    def _ws(self):
        from websockets.sync.client import connect
        while not self._stop.is_set():
            try:
                with connect(WS, max_size=None) as ws:
                    ws.send(json.dumps({"type": "subscribe", "data": {"topics": self.TOPICS}}))
                    while not self._stop.is_set():
                        try:
                            m = json.loads(ws.recv(timeout=1.0))
                        except TimeoutError:
                            continue
                        self._add(m.get("type"), m.get("data"))
            except Exception:
                time.sleep(1.0)

    def _plate(self):
        while not self._stop.is_set():
            try:
                self._add("turntable", call(TT, timeout=2))
            except Exception:
                pass
            time.sleep(0.5)

    def _flush(self):
        import gzip
        while not self._stop.wait(30):
            self.flush(gzip)

    def flush(self, gzip=None) -> None:
        import gzip as gz
        with self.lock:
            rows, self.buf = self.buf, []
        if rows:
            with gz.open(self.out / f"{time.strftime('%Y%m%d-%H')}.jsonl.gz", "at") as f:
                f.write("\n".join(rows) + "\n")

    def close(self) -> None:
        self._stop.set()
        self.flush()


class BusWatch:
    """Tails the log of the orca-ui listening on hw.UI's port (its stdout, found again after a
    restart) and sets BUS_STUCK while bus errors keep coming: a line of BAD within the last 3 s."""

    BAD = ("Port is in use", "Sync read failed", "Device not configured", "Port handler in use")

    def __init__(self, log=print):
        self.log = log
        self._stop = threading.Event()
        threading.Thread(target=self._run, daemon=True).start()

    @staticmethod
    def _logfile() -> str | None:
        import subprocess
        port = UI.rsplit(":", 1)[1].split("/")[0]
        pid = subprocess.run(["lsof", "-ti", f"tcp:{port}", "-sTCP:LISTEN"], capture_output=True, text=True).stdout.split()
        if not pid:
            return None
        out = subprocess.run(["lsof", "-a", "-p", pid[0], "-d", "1", "-Fn"], capture_output=True, text=True).stdout.split("\n")
        return next((l[1:] for l in out if l.startswith("n/")), None)

    def _run(self):
        path, f, last_bad, t_path = None, None, 0.0, 0.0
        while not self._stop.is_set():
            now = time.time()
            if now - t_path > 15:
                t_path = now
                try:
                    p = self._logfile()
                except Exception:
                    p = None
                if p and p != path:
                    if f:
                        f.close()
                    path, f = p, open(p, errors="replace")
                    f.seek(0, 2)
            hit = False
            if f:
                for line in f.readlines():
                    if any(b in line for b in self.BAD):
                        hit = True
            if hit:
                last_bad = now
                if not BUS_STUCK[0]:
                    BUS_STUCK[0] = now
            elif BUS_STUCK[0] and now - last_bad > 3:
                self.log(f"bus healthy again after {now - BUS_STUCK[0]:.0f} s of errors")
                BUS_STUCK[0] = 0.0
            time.sleep(0.5)

    def stuck(self) -> bool:
        return bool(BUS_STUCK[0]) and time.time() - BUS_STUCK[0] > BUS_STUCK_S

    def close(self):
        self._stop.set()


class Stream:
    """The latest message of each websocket topic."""

    TOPICS = ["joints.estimate", "joints.target", "motors.telemetry", "status", "control.state", "tactile.forces"]

    def __init__(self):
        self.latest: dict[str, dict] = {}
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        t0 = time.time()
        while "joints.estimate" not in self.latest and time.time() - t0 < 5:
            time.sleep(0.05)

    def _run(self):
        from websockets.sync.client import connect
        while not self._stop.is_set():
            try:
                with connect(WS, max_size=None) as ws:
                    ws.send(json.dumps({"type": "subscribe", "data": {"topics": self.TOPICS}}))
                    while not self._stop.is_set():
                        try:
                            m = json.loads(ws.recv(timeout=1.0))
                        except TimeoutError:
                            continue
                        self.latest[m.get("type")] = {**m.get("data", {}), "_t": time.time()}
            except Exception:
                time.sleep(0.5)

    def get(self, topic: str) -> dict:
        return self.latest.get(topic, {})

    def close(self):
        self._stop.set()


class Hand:
    def __init__(self, stream: Stream):
        self.s = stream
        self.target: dict[str, float] | None = None

    def status(self) -> dict:
        return call("/status")

    def torque(self, on: bool) -> None:
        if on:
            if TORQUE_LATCH[0] is not None:     # off by the operator or an E-STOP: never on again by the run
                raise Abort(latch_message())
            seed = call("/torque/enable", {})["seed"]
            self.target = {j: float(v) for j, v in seed.items()}
        else:
            call("/torque/disable", {})
            self.target = None

    def estimate(self) -> dict[str, float]:
        return dict(self.s.get("joints.estimate").get("angles", {}))

    def motors(self) -> dict:
        return call("/motors/direct")

    def guard(self) -> None:
        """Abort when the torque went off behind our back (e-stop), a motor reports an error,
        or a motor is too hot; the disk is checked too."""
        import shutil
        if DEAD:
            retry_dead(self)
        if BUS_STUCK[0] and time.time() - BUS_STUCK[0] > BUS_STUCK_S:
            raise BusStuck(f"orca-ui bus stuck for {time.time() - BUS_STUCK[0]:.0f} s (Port is in use / sync read failed)")
        m = self.motors()["motors"]
        bad = [x for x in m if x["hw_error"] and x["joint"] not in DEAD]
        if bad:
            raise MotorFault(f"hardware error {[(x['joint'], x['hw_error'], x.get('hw_error_flags')) for x in bad]}",
                             [self._fault_info(x) for x in bad])
        st = self.status()
        if self.target is not None and not st.get("torque_enabled"):
            if RESILIENT:
                raise TorqueLost("torque went off behind the runner's back")
            latch_torque("it went off while the run held the hand (the operator's torque off, an E-STOP or the console losing the hand)")
            raise Abort("torque went off (e-stop?)")
        hot = max([x["temp_c"] for x in m if x["joint"] not in DEAD and x.get("temp_c") is not None] or [0.0])
        if hot >= ABORT_TEMP_C:
            if RESILIENT:
                raise Hot(f"motor at {hot:.0f} °C", [self._fault_info(x) for x in m
                                                     if x.get("temp_c") is not None and x["temp_c"] >= ABORT_TEMP_C])
            raise Abort(f"motor at {hot:.0f} °C")
        if shutil.disk_usage(Path.home()).free / 1e9 < MIN_FREE_GB:
            raise Abort("disk almost full")
        beat("guard")

    @staticmethod
    def _fault_info(x: dict) -> dict:
        return {"id": x["id"], "joint": x["joint"], "hw_error": x["hw_error"], "flags": x.get("hw_error_flags"),
                "temp_c": x["temp_c"], "current_ma": x["current_ma"], "position": x["position"]}

    def check_tracking(self, sample: dict, assumed: dict[str, float], skip: set[str] = frozenset()) -> None:
        """A joint far from its target while its motor pulls hard: stuck (a jam), not just slow."""
        if self.target is None:
            return
        stuck = []
        for k, j in enumerate(sample["motor_joint"]):
            if j in skip or j not in self.target or j not in assumed:
                continue
            err = abs(assumed[j] - self.target[j])
            if err > TRACK_DEG and (abs(sample["current_ma"][k]) > TRACK_MA or err > 2 * TRACK_DEG):
                stuck.append({"id": sample["motor_ids"][k], "joint": j, "hw_error": 0, "flags": ["stuck"],
                              "temp_c": sample["temp_c"][k], "current_ma": sample["current_ma"][k],
                              "position": sample["motor_pos"][k], "target_deg": self.target[j],
                              "assumed_deg": round(assumed[j], 1)})
        if stuck:
            raise MotorFault(f"stuck {[(s['joint'], s['assumed_deg'], s['target_deg']) for s in stuck]}", stuck)

    def hottest(self) -> float:
        """The hottest motor's temperature; a motor whose temperature is missing (a bus dropout) is left out."""
        return max((x["temp_c"] for x in self.motors()["motors"] if x.get("temp_c") is not None), default=0.0)

    def cool_if_hot(self, log=print, cool_to: float = 45.0, max_wait_s: float = 1800) -> None:
        """Above PAUSE_TEMP_C: torque off until every motor is below `cool_to`, then on again."""
        hot = self.hottest()
        if hot < PAUSE_TEMP_C:
            return
        log(f"cooling: {hot:.0f} °C, torque off")
        held = self.target is not None
        self.torque(False)
        t0 = time.time()
        while self.hottest() > cool_to:
            if time.time() - t0 > max_wait_s:
                if not RESILIENT or self.hottest() >= SAFETY_C:
                    raise Safety(f"SAFETY: still {self.hottest():.0f} °C after {max_wait_s / 60:.0f} min of cooling")
                log(f"still {self.hottest():.0f} °C after {max_wait_s / 60:.0f} min of cooling: going on")
                break
            beat("cooling")
            time.sleep(10)
        log(f"cooled to {self.hottest():.0f} °C after {time.time() - t0:.0f} s")
        if held:
            self.torque(True)

    def move(self, goal: dict[str, float], speed: float = RAMP_DEG_S) -> None:
        """Ramp every joint linearly to the goal (deg) at `speed`, streaming targets."""
        if self.target is None:
            raise RuntimeError("torque is off")
        start = dict(self.target)
        goal = {**start, **goal}
        span = max(abs(goal[j] - start[j]) for j in goal)
        n = max(1, int(np.ceil(span / speed * RAMP_HZ)))
        for k in range(1, n + 1):
            f = k / n
            if PLATE_MOVING[0] > time.time():
                raise Safety("SAFETY: hand target while the plate moves")
            HAND_MOVED[0] = time.time()
            call("/joints/target", {"angles": {j: start[j] + f * (goal[j] - start[j]) for j in goal if j not in DEAD}})
            time.sleep(1.0 / RAMP_HZ)
        self.target = goal

    SAMPLE_TRIES = 5              # a motor read without a position or current (a bus dropout) is read again
    SAMPLE_RETRY_S = 0.2

    def read_motors(self) -> list[dict]:
        """The motors' direct reads with every position and current present: a read missing one (a bus
        dropout answers None) is taken again, up to SAMPLE_TRIES times; still missing, an ApiError
        naming the motors (the night's recovery reconnects and the pose is taken again)."""
        for k in range(self.SAMPLE_TRIES):
            m = self.motors()["motors"]
            missing = [x.get("id") for x in m if x.get("position") is None or x.get("current_ma") is None]
            if m and not missing:
                return m
            time.sleep(self.SAMPLE_RETRY_S)
        raise ApiError(f"motor reads without a position or current {self.SAMPLE_TRIES} times running "
                       f"(motors {', '.join(map(str, missing)) or 'none answered'}): a bus dropout?")

    def sample(self, n: int = 5, period: float = 0.1) -> dict:
        """Averaged motor positions/currents and the orca_core joint estimate, at rest (read_motors:
        a read with a reading missing is taken again)."""
        pos, cur, est, temps, errs, tac = [], [], [], [], [], []
        for _ in range(n):
            f = self.s.get("tactile.forces").get("forces")
            if f:
                tac.append(f)
            m = self.read_motors()
            pos.append([x["position"] for x in m])
            cur.append([x["current_ma"] for x in m])
            temps.append([x.get("temp_c") for x in m])
            errs.append([x["hw_error"] or 0 for x in m])
            est.append(self.estimate())
            time.sleep(period)
        ids = [x["id"] for x in m]
        joints = [x["joint"] for x in m]
        pos, cur = np.array(pos), np.array(cur)
        return {
            "motor_ids": ids, "motor_joint": joints,
            "motor_pos": pos.mean(0).tolist(), "motor_pos_std": pos.std(0).tolist(),
            "current_ma": cur.mean(0).tolist(),
            "temp_c": [max((t for t in col if t is not None), default=None) for col in zip(*temps)],
            "hw_error": np.max(errs, 0).tolist(),
            "estimate": {j: float(np.mean([e[j] for e in est if e.get(j) is not None] or [np.nan])) for j in est[-1]},
            "target": dict(self.target or {}),
            "tactile": {k: np.mean([t[k] for t in tac if k in t], 0).round(4).tolist() for k in tac[-1]} if tac else None,
        }


def hand_run_settings() -> dict:
    """The rig's hand-run settings (RigConfig.hand_study: plate and hand speeds, the plate's wait) of
    the run's rig; the defaults when it cannot be loaded."""
    from visual_calibration.rig_config import HAND_STUDY_DEFAULTS, RigConfig
    try:
        from hand_study import paths
        return RigConfig.load(rig_id=paths.run_rig_id()).hand_study
    except Exception as e:
        print(f"hand-run settings: the rig config did not load ({e}); the defaults", flush=True)
        return dict(HAND_STUDY_DEFAULTS)


def hand_run_plate(hs: dict | None = None) -> dict:
    """Turntable's arguments as a hand run turns the plate: held through each photo, at the run's own
    speed and wait (hand_run_settings, or `hs`)."""
    hs = hs or hand_run_settings()
    return {"hold": True, "speed_deg_s": float(hs["plate_speed_deg_s"]), "settle_s": float(hs["plate_settle_s"])}


class Turntable:
    """The plate through orca-ui. hold (the default): every move asks for the torque to stay on at
    its stop, so the plate holds through the photo: released, the hand's cables pulled it up to 15°
    off its stop before the photo (2026-11-26); held, 0 of 35 views were off by more than MISS_DEG
    (max 1.0°), same pose time, motor 34-35 °C. The console's hold lease drops the torque once the
    moves stop coming (orca-ui's HOLD_LEASE_S, the run gone or hung); off() drops it at once (the
    run's end, its abort), as do the console's Stop and E-STOP. turntable.yaml's hold_after_move
    stays false: a manual move releases. A hot plate motor (orca-ui refuses a held move above 60 °C)
    waits like the hand's motors: torque off until it is at COOL_TO_C, then the same step again;
    still hot after COOL_WAIT_S, the run stops (Abort). A target it cannot reach STUCK_AFTER times
    (PLATE_MISSES, across calls) pauses the run for the operator under the console (PAUSE,
    ask_operator): hand and plate hold where it gave up so the taut cable shows."""

    COOL_TO_C = 55.0
    COOL_WAIT_S = 600.0
    COOL_POLL_S = 10.0

    def __init__(self, hold: bool = True, speed_deg_s: float | None = None, settle_s: float | None = None):
        """speed_deg_s, settle_s: asked of orca-ui with every move (a hand run's own, hand_run_settings);
        None: the console's (turntable.yaml's speed, the rig sweep's stops.settle_s). `hand`: the run's
        hand (collect sets it), held through a pause and let go with the plate."""
        self.hold = hold
        self.speed_deg_s, self.settle_s = speed_deg_s, settle_s
        self.log = print
        self.hand: Hand | None = None

    def state(self) -> dict:
        return call(TT)

    STEP_DEG = 360.0          # one move per leg (30 Nov: the 15° steps cost ~0.2 s each); a failed one
    RETRY_STEPS = (15.0, 5.0)  # goes on in 15° steps (the heavier hand's plate stalled on a long one)
    MISS_DEG = 1.5            # the photo keeps the measured angle; only a real miss matters

    def _go(self, angle: float, step: float) -> None:
        cur = float(self.state()["angle"])
        n = max(1, int(np.ceil(abs(angle - cur) / step - 1e-6)))
        for k in range(1, n + 1):
            wait = HAND_SETTLE_S - (time.time() - HAND_MOVED[0])
            if wait > 0:                       # the hand's last target is fresh: let it settle first
                time.sleep(wait)
            self._step(round(cur + (angle - cur) * k / n, 3), last=k == n)
        got = float(self.state()["angle"])
        if abs(got - angle) > self.MISS_DEG:
            raise ApiError(f"turntable missed the stop: at {got:.2f}, wanted {angle:.2f}")

    def _step(self, to: float, last: bool = True) -> None:
        """One move; refused because the motor is hot: cool, then the same move again. Only the last
        step to a stop ends turning up (orca-ui's approach_up: a step down first goes below its
        target, then up; the steps on the way skip that)."""
        while True:
            PLATE_MOVING[0] = time.time() + 30.0
            try:
                call(TT + "/move", {"angle": to, "hold": self.hold, **({} if last else {"approach_up": False}),
                                    **({"speed_deg_s": self.speed_deg_s} if self.speed_deg_s is not None else {}),
                                    **({"settle_s": self.settle_s} if self.settle_s is not None else {})})
                return
            except ApiError as e:
                if "let it cool" not in str(e):
                    raise
                self.cool(str(e))
            finally:
                PLATE_MOVING[0] = 0.0

    def cool(self, why: str) -> None:
        """Torque off until the plate motor is at COOL_TO_C (its temperature from orca-ui); Abort
        after COOL_WAIT_S."""
        self.off()
        self.log(f"plate motor hot ({why}): torque off, waiting for {self.COOL_TO_C:.0f} °C")
        t0 = time.time()
        while True:
            temp = self.state().get("temperature_c")
            if temp is not None and temp <= self.COOL_TO_C:
                self.log(f"plate motor cooled to {temp:.0f} °C after {time.time() - t0:.0f} s")
                return
            if time.time() - t0 > self.COOL_WAIT_S:
                raise Abort(f"the turntable motor is still at {temp} °C after {self.COOL_WAIT_S / 60:.0f} min "
                            f"of cooling (a held move needs {self.COOL_TO_C:.0f} °C or less): check the plate "
                            "turns freely and the motor's PWM cap")
            beat("plate cooling")
            time.sleep(self.COOL_POLL_S)

    def move(self, angle: float, log=print) -> dict:
        """In one move (STEP_DEG), then RETRY_STEPS (the heavier hand's plate stalled on a long one); a stall, lag or
        missed stop: torque off, then again in smaller steps; still failing there: an error. A hot
        motor: cooled first (cool), never counted as a failure. A move that fell short (REACH) counts
        for its target in PLATE_MISSES, across calls (a step retried by night.py goes on counting)
        until the target is reached; at STUCK_AFTER under the console (PAUSE) the run pauses for the
        operator (ask_operator) instead, and their Try again goes on down the ladder (its smallest
        step from its end on), the target's count at 0 again. Without PAUSE only a warning is said."""
        self.log = log
        beat(f"plate {angle:.0f}")
        key = round(float(angle), 1)
        steps = (self.STEP_DEG, *self.RETRY_STEPS)
        k = tries = 0
        while True:
            step = steps[min(k, len(steps) - 1)]
            k += 1
            try:
                self._go(float(angle), step)
                PLATE_MISSES.pop(key, None)
                return self.state()
            except ApiError as e:
                at = self.state().get("angle")
                short = any(r in str(e) for r in REACH)
                if short:
                    PLATE_MISSES[key] = PLATE_MISSES.get(key, 0) + 1
                n = PLATE_MISSES.get(key, 0)
                if short and n >= STUCK_AFTER and PAUSE is not None:
                    log(f"turntable to {angle:g} (steps {step:g}): {e}; at {at}")
                    self.ask_operator(float(angle), at, n, e, log)     # the target's count is 0 again
                    tries = 0
                    continue
                if short and n >= STUCK_AFTER:
                    log(f"WARNING: the plate can't reach {angle:g}° (stops at {_deg(at)}), {n} tries: no operator "
                        "to ask (not the console's run), retrying")
                tries += 1
                log(f"turntable to {angle:g} (steps {step:g}): {e}; at {at}, torque off, retrying smaller")
                self.off()
                time.sleep(2.0)
                if tries >= len(steps):
                    raise ApiError(f"turntable kept failing near {at} on the way to {angle:g}: {e}")

    def ask_operator(self, target: float, at, tries: int, err: Exception, log=print) -> None:
        """The plate cannot reach `target` (it gave up at `at`, after `tries` attempts): the run pauses
        for the operator (PAUSE). The plate holds at `at` (a held move there, again every
        STUCK_RENEW_S under orca-ui's hold lease; refused hot, MAX_HOLD_TEMP_C, it is let go) and the
        hand its pose (torque on, as it was), so the taut cable shows. Both are let go after
        STUCK_HOLD_S, or once the hand's hottest motor is at PAUSE_TEMP_C (the run's heat rule), said
        in the log and on the console. Returns on the operator's Try again; a hand let go meanwhile:
        Reshoot (the pose again from its start, with the torque on again). Nobody answered in
        STUCK_WAIT_S: Abort. The console's Stop and E-STOP kill the run, whatever it is doing."""
        p = PAUSE
        hand = self.hand if self.hand is not None and self.hand.target is not None else None
        t0 = time.time()
        ev = {"id": f"{t0:.3f}", "kind": "plate_stuck", "target": round(target, 1),
              "at": None if at is None else round(float(at), 1), "tries": tries, "since": t0,
              "hold_s": STUCK_HOLD_S, "wait_s": STUCK_WAIT_S, "plate_held": False, "hand_held": hand is not None,
              "let_go": None, "error": str(err)[:300]}
        log(f"WARNING: the plate can't reach {target:g}° (stops at {_deg(at)}) after {tries} tries: the run pauses "
            f"for the operator, the hand and the plate holding there (at most {STUCK_HOLD_S / 60:.0f} min); check "
            "the hand's and the turntable's cables near this position, then Try again on the console")
        p.resume.unlink(missing_ok=True)
        self._misses = 0
        ev["plate_held"] = self._hold_at(at, ev, hand, log) is not False
        p.show(ev)
        if p.on_start is not None:
            try:
                p.on_start(dict(ev))
            except Exception as x:
                log(f"plate pause: its record: {x!r}")
        renewed, how = time.time(), "ended"
        try:
            while not p.answered(ev["id"]):
                now = time.time()
                if now - t0 > STUCK_WAIT_S:
                    how = "no answer"
                    self._let_go(ev, hand, "nobody answered", log)
                    raise Abort(f"the plate could not reach {target:g}° (stops at {_deg(at)}) and nobody answered "
                                f"the pause in {STUCK_WAIT_S / 60:.0f} min: check the cables near this position, "
                                "then measure again")
                if (ev["plate_held"] or ev["hand_held"]) and now - t0 >= STUCK_HOLD_S:
                    self._let_go(ev, hand, f"held {STUCK_HOLD_S / 60:.0f} min", log)
                    p.show(ev)
                elif (ev["plate_held"] or ev["hand_held"]) and now - renewed >= STUCK_RENEW_S:
                    renewed = now
                    if self._keep_holding(ev, at, hand, log):
                        p.show(ev)
                beat("paused: the plate cannot reach its target")
                time.sleep(STUCK_POLL_S)
            how = "resumed"
            PLATE_MISSES[round(float(target), 1)] = 0          # Try again: this target counted from 0 again
        finally:
            ended = time.time()
            p.clear()
            if p.on_end is not None:
                try:
                    p.on_end({**ev, "ended": ended, "paused_s": round(ended - t0, 1), "how": how})
                except Exception as x:
                    log(f"plate pause: its record: {x!r}")
        log(f"plate: Try again after {(ended - t0) / 60:.1f} min paused at {_deg(at)} (wanted {target:g}°)"
            + (": the hand was let go, the pose is taken again" if hand is not None and hand.target is None else ""))
        if hand is not None and hand.target is None:
            if str(ev["let_go"]).startswith("the hand's motors reached"):
                self._cool_hand(hand, log)                 # the run's heat rule before the torque goes on again
            raise Reshoot(f"the hand was let go during the pause ({ev['let_go']})")

    @staticmethod
    def _cool_hand(hand: "Hand", log) -> None:
        """A hand let go hot (PAUSE_TEMP_C) cools to COOL_TO_C with the torque off before its pose is
        taken again, as collect's own rule after a hot pose (Hand.cool_if_hot); still at SAFETY_C after an
        hour: Safety."""
        t0 = time.time()
        while hand.hottest() > COOL_TO_C:
            if time.time() - t0 > 3600:
                if hand.hottest() >= SAFETY_C:
                    raise Safety(f"SAFETY: still {hand.hottest():.0f} °C after an hour of cooling")
                break
            beat("cooling after the plate's pause")
            time.sleep(10)
        log(f"the hand cooled to {hand.hottest():.0f} °C after {time.time() - t0:.0f} s: the pose is taken again")

    HOLD_MISSES = 2               # renewals refused in passing ("busy", a lost request) before the plate is let go
    FINAL = ("let it cool", "hardware error", "connect", "home the turntable")

    def _hold_at(self, at, ev: dict, hand: "Hand | None", log) -> bool | None:
        """The plate held at `at` (a held move there that ends turning down: no low point): True when it
        holds; None for a refusal in passing ("busy", a lost request: the next renewal tries again, the
        20 s lease leaves room), False once the plate is let go (refused hot, a hardware error, or
        HOLD_MISSES in a row), said in `ev` in a few words; refused for an E-STOP: both let go and the
        run stops."""
        if at is None:
            return False
        PLATE_MOVING[0] = time.time() + 30.0
        try:
            call(TT + "/move", {"angle": round(float(at), 2), "hold": True, "approach_up": False, "settle_s": 0.0,
                                **({"speed_deg_s": self.speed_deg_s} if self.speed_deg_s is not None else {})})
            self._misses = 0
            return True
        except (ApiError, OSError) as e:           # OSError: urllib's URLError, a timeout
            text = _detail(e)
            if "E-STOP" in text:
                self._let_go(ev, hand, "E-STOP", log)
                raise Abort(f"E-STOP during the plate's pause: {text}") from None
            self._misses = getattr(self, "_misses", 0) + 1
            final = any(f in text for f in self.FINAL)
            if not final and self._misses < self.HOLD_MISSES:
                log(f"plate pause: the hold was not renewed ({text}): again at the next renewal")
                return None
            why = "the plate motor is hot" if "let it cool" in text else f"the plate could not be held: {text[:80]}"
            ev["let_go"] = why
            log(f"WARNING: plate pause: {why}: the plate is let go (torque off)")
            self.off()
            return False
        finally:
            PLATE_MOVING[0] = 0.0

    def _keep_holding(self, ev: dict, at, hand: "Hand | None", log) -> bool:
        """The hold renewed (the plate's lease) and the run's heat rule checked on the hand; True when
        what is held changed (said in `ev`). A plate released meanwhile (the console's torque off, its
        lease run out) or turned off `at` (by hand) is let go, never driven back: the operator may be at it."""
        before = (ev["plate_held"], ev["hand_held"])
        if ev["plate_held"]:
            try:
                st = self.state()
                moved = st.get("angle") is not None and abs(float(st["angle"]) - float(at)) > self.MISS_DEG
                released = not st.get("torque") or moved
            except Exception:                      # a read lost: the renewal decides
                released = False
            if released:
                ev.update(plate_held=False, let_go=ev["let_go"] or "the plate's torque went off")
                log("WARNING: plate pause: the plate was released or turned: it is not held again")
            else:
                ev["plate_held"] = self._hold_at(at, ev, hand, log) is not False
        if ev["hand_held"] and hand is not None:
            try:
                hot = hand.hottest()
                on = hand.status().get("torque_enabled")
            except Exception as e:                 # a read lost: the next renewal looks again
                log(f"plate pause: the hand's state: {e}")
                hot, on = 0.0, True
            if hot >= PAUSE_TEMP_C:
                self._let_go(ev, hand, f"the hand's motors reached {hot:.0f} °C", log)
            elif not on:
                hand.target = None                 # turned off elsewhere: Try again takes the pose again
                ev.update(hand_held=False, let_go=ev["let_go"] or "the hand's torque went off")
                log("WARNING: plate pause: the hand's torque went off")
        return before != (ev["plate_held"], ev["hand_held"])

    def _let_go(self, ev: dict, hand: "Hand | None", why: str, log) -> None:
        if ev["hand_held"] and hand is not None:
            try:
                hand.torque(False)
            except Exception as e:
                hand.target = None
                log(f"plate pause: hand torque off: {e}")
        self.off()
        if ev["plate_held"] or ev["hand_held"]:
            log(f"WARNING: plate pause: {why}: torque off (hand and plate); Try again turns it on again"
                + (" and takes the pose again" if ev["hand_held"] else ""))
        ev.update(plate_held=False, hand_held=False, let_go=why)

    def off(self) -> None:
        try:
            call(TT + "/torque-off", {})
        except Exception:
            pass


class Camera:
    """The rig's cameras through orca-ui, which owns them (visual_calibration.rig_cameras): its
    preflight first (which stream is which camera, controls locked; raises before anything moves),
    then stills on request. shots(): every enabled camera's JPEG at this moment; grab(): one
    camera's frame, decoded."""

    def __init__(self):
        self.fake = os.environ.get("STUDY_FAKE_CAMERA")          # a dry run: this photo, no camera
        if self.fake:
            import cv2
            self.img = cv2.imread(self.fake)
            self.names = ["a"]
            return
        self.preflight()

    def preflight(self) -> dict:
        r = call("/visual-calibration/cameras/preflight", {"tiles": False})
        self.names = list(r["indices"])
        return r

    def _again(self, get):
        """get(); once more after a new preflight when orca-ui wants one (a capture reopened: a replug)."""
        try:
            return get()
        except ApiError as e:
            if ": 409 " not in str(e) or "preflight" not in str(e):
                raise
        self.preflight()
        return get()

    def shots(self) -> dict[str, bytes]:
        """{camera: JPEG (quality 95)} of every camera, all taken after this call."""
        if self.fake:
            import cv2
            return {"a": cv2.imencode(".jpg", self.img, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()}
        import base64
        r = self._again(lambda: call("/visual-calibration/cameras/stills?format=jpg&quality=95"))
        return {c: base64.b64decode(v) for c, v in r["cameras"].items()}

    def grab(self, cam: str = "a") -> np.ndarray:
        import cv2
        if self.fake:
            return self.img.copy()
        data = self._again(lambda: fetch(f"/visual-calibration/cameras/{cam}/still?format=jpg&quality=95"))
        return cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)

    def close(self):
        """Nothing to release: orca-ui keeps the cameras open for its whole life."""
