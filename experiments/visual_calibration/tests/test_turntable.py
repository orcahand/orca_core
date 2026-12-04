"""The turntable driver on the mock Dynamixel with the rig's hard stop."""
import time

import numpy as np
import pytest

from visual_calibration import turntable as tt
from visual_calibration.rig_config import RigConfig
from visual_calibration.turntable import Turntable, TurntableError


def cfg():
    return RigConfig.load().raw["turntable"]


def test_config_is_its_own_file():
    rig = RigConfig.load()
    assert rig.raw["turntable"]["motor"]["model"] in SOFT          # a model the limits below are known for
    assert rig.turntable_calibration_path.endswith("turntable_calibration.yaml")


def test_home_into_the_stop_then_move():
    t = Turntable.open(cfg(), mock=True)
    with pytest.raises(TurntableError, match="home"):
        t.move(30.0)
    s = t.home()
    assert s.homed and s.zero_from == "homing" and abs(s.angle - 1.0) < 0.5      # backed off the stop
    assert abs(t.zero - t.client._min_pos) < 0.06
    assert abs(t.move(135.0).angle - 135.0) < 0.1
    with pytest.raises(TurntableError, match="outside the travel"):
        t.move(330.0)
    t.move(10.0)
    t.client._max_motor_pos = t.zero + 1.0                     # something in the way at ~57°
    with pytest.raises(TurntableError, match="blocked"):
        t.move(100.0)
    t.close()


def test_calibrate_maps_motor_to_plate_and_survives_a_power_cycle():
    t = Turntable.open(cfg(), mock=True)
    cal = t.calibrate(save=False)
    assert abs(cal["travel_deg"] - 320.0) < 1.0 and cal["homing_spread_deg"] < 0.5
    assert len(cal["stops_motor_deg"]) == 22
    assert abs(cal["stops_motor_deg"][90.0] - cal["zero_motor_deg"] - 90.0) < 0.2
    assert 0 <= cal["zero_in_turn_ticks"] < 4096
    t.move(200.0)

    # Power cycle: the multi-turn count is gone, the in-turn position stays.
    client = t.client
    client._pos[t.motor_id] = float(client._pos[t.motor_id] % (2 * np.pi))
    client._min_pos, client._max_motor_pos = -100.0, 100.0
    again = Turntable(client, t.motor_id, cfg(), mock=True, calibration=cal)
    again._zero_from_calibration()
    s = again.state()
    assert s.homed and s.zero_from == "calibration" and abs(s.angle - 200.0) < 0.2


def test_calibrate_catches_a_wrong_gear_ratio():
    c = cfg()
    c = {**c, "motor": {**c["motor"], "gear_ratio": 2.0}}
    t = Turntable.open(c, mock=True)
    with pytest.raises(TurntableError, match="gear_ratio"):
        t.calibrate(save=False)


def test_find_rig_bus_takes_the_board_with_one_motor(monkeypatch):
    buses = {"/dev/hand": [{"id": i, "baud_rate": 1000000, "model_name": "XC330"} for i in range(1, 18)],
             "/dev/rig": [{"id": 3, "baud_rate": 57600, "model_name": "XC430-T240BB-T"}]}
    monkeypatch.setattr(tt, "_candidate_ports", lambda board, kind, serial_no: (list(buses), []))
    monkeypatch.setattr(tt, "_usb_serial", lambda port: "RIG123")

    class Scanner:
        def __init__(self, *a):
            pass

        def scan_for_motors(self, port, id_range, bauds):
            return buses[port]

    monkeypatch.setattr(tt, "motor_client_class", lambda kind: Scanner)
    bus = tt.find_rig_bus(cfg())
    assert (bus.port, bus.motor_id, bus.baudrate, bus.usb_serial) == ("/dev/rig", 3, 57600, "RIG123")
    with pytest.raises(TurntableError, match="exactly one motor"):
        tt.find_rig_bus(cfg(), motor_id=5)
    buses["/dev/rig"] = []
    with pytest.raises(TurntableError, match="/dev/rig: board found, no motor on its bus"):
        tt.find_rig_bus(cfg())


def test_probe_is_retried(monkeypatch):
    from orca_core.hardware.sensing import serial_discovery as sd
    replies = iter([None, None, sd.OrcaBoardInfo(role="motor")])
    monkeypatch.setattr(sd, "probe_orca_info", lambda port, timeout: next(replies))
    assert tt._board_role("/dev/x") == "motor"


# Per rig motor: PWM cap, stall lag (deg) and position P gain it may run at. XC430-T240BB-T: no
# current control, the PWM cap is all that limits the force on the stop, and P 700 hunts while
# holding. XC330-T288-T (the rig's motor since 2026-11-09): PWM 0.3, P 1200 (400 left 1.5 deg droop).
SOFT = {"XC430-T240BB-T": (0.2, 2.0, 699), "XC430-W240-T": (0.2, 2.0, 699), "XC330-T288-T": (0.3, 3.5, 1200)}


def test_slow_and_soft_by_default():
    m = cfg()["motor"]
    pwm, lag, kp = SOFT[m["model"]]
    assert m["speed_deg_s"] <= 10 and m["homing_speed_deg_s"] <= 5 and m["pwm"] <= pwm and m["stall_lag_deg"] <= lag
    t = Turntable.open(cfg(), mock=True, torque=True)
    assert t.client.pwm_fraction[t.motor_id] == pytest.approx(m["pwm"])
    assert t.client._servo_gains[t.motor_id].kp == m["position_p_gain"] <= kp
    assert t.torque and t.state().torque
    t.close()


def test_homing_without_a_stop_gives_up_and_releases():
    t = Turntable.open(cfg(), mock=True)
    t.client._min_pos, t.client._max_motor_pos = -100.0, 100.0          # no stop at all
    start = t._motor()
    with pytest.raises(TurntableError, match="no hard stop within 340"):
        t.home()
    assert abs(np.degrees(start - t._motor()) - 340.0) < 1.0 and not t.torque


def test_any_error_or_interrupt_releases_the_torque(monkeypatch):
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.client._max_motor_pos = t.zero + 1.0
    with pytest.raises(TurntableError, match="blocked"):
        t.move(100.0)
    assert not t.torque
    t.move(10.0, hold=True)                                            # torque back on for the next move
    assert t.torque

    def boom(*a, **kw):
        raise KeyboardInterrupt
    monkeypatch.setattr(t, "_ramp", boom)
    with pytest.raises(KeyboardInterrupt):
        t.move(20.0)
    assert not t.torque and not t.lock.locked()
    monkeypatch.setattr(t, "_ramp", lambda *a, **kw: (_ for _ in ()).throw(OSError("port gone")))
    with pytest.raises(TurntableError, match="port gone.*torque released"):
        t.move(20.0)
    assert not t.torque


def test_state_while_busy_does_not_touch_the_bus():
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.move(30.0)
    with t.lock:
        reads = []
        t.client.read_position_velocity_current = lambda: reads.append(1)
        s = t.state()
    assert s.busy and abs(s.angle - 30.0) < 0.1 and not reads


def test_uncalibrated_turntable_is_flagged():
    from visual_calibration.checks import turntable
    assert turntable(RigConfig.load(), {})[0]["code"] == "turntable_uncalibrated"
    assert turntable(RigConfig.load(), {"zero_in_turn_deg": 0.0}) == []


def test_connected_with_the_torque_off_reads_the_angle():
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.move(40.0)
    t.release()
    assert not t.torque and abs(t.state().angle - 40.0) < 0.1          # free plate, angle still read
    t.move(60.0)
    assert not t.torque and abs(t.angle() - 60.0) < 0.1
    t.close()
    free = Turntable.open(cfg(), mock=True, torque=False)
    assert not free.torque and not free.state().torque
    free.close()


def test_the_torque_is_off_whenever_the_plate_stops():
    """Connect, home, move, calibrate: torque on only while it turns; a sweep's photo holds it."""
    m = cfg()["motor"]
    assert m["hold_after_move"] is False
    t = Turntable.open(cfg(), mock=True)
    seen = []
    ramp = t._ramp
    t._ramp = lambda *a, **kw: (seen.append(t.torque), ramp(*a, **kw))[1]
    assert not t.torque
    t.home()
    assert not t.torque
    t.move(30.0)
    assert not t.torque and abs(t.angle() - 30.0) < 0.1
    t.move(45.0, hold=True)
    assert t.torque and t.state().torque
    t.move(50.0)
    assert not t.torque
    t.calibrate(save=False)
    assert not t.torque and seen and all(seen)                         # on while turning
    t.close()
    held = Turntable.open({**cfg(), "motor": {**m, "hold_after_move": True}}, mock=True)
    held.home()
    held.move(20.0)
    assert held.torque
    held.close()


def test_an_abort_ends_the_motion_within_a_tick_and_releases_the_torque():
    """A one-button chain's Stop / E-STOP: asked before the torque goes on and at every tick."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    ticks = []

    def abort():
        ticks.append(t.angle(cached=True))
        return len(ticks) > 5
    with pytest.raises(TurntableError, match="stopped"):
        t.move(200.0, hold=True, abort=abort)
    assert not t.torque and t.angle() < 100.0 and len(ticks) == 6
    with pytest.raises(TurntableError, match="stopped"):
        t.move(10.0, hold=True, abort=lambda: True)
    assert not t.torque and not t.lock.locked()
    t.move(30.0)
    assert abs(t.angle() - 30.0) < 0.5, "the next move without one runs"


def test_a_torque_off_the_motor_did_not_take_still_says_the_torque_is_on(monkeypatch, caplog):
    """set_torque_enabled names the ids it could not set and does not raise: the flag stayed off
    while the motor held the plate, and the console's watchdog (it skips a plate whose torque is
    off) never tried again."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    set_torque = t.client.set_torque_enabled
    fail = ["ids", "raise"]

    def flaky(ids, on, *a, **kw):
        if not on and fail:
            if fail.pop(0) == "raise":
                raise OSError("port gone")
            return list(ids)
        return set_torque(ids, on, *a, **kw)
    monkeypatch.setattr(t.client, "set_torque_enabled", flaky)
    t.move(30.0)                                                       # not held: the torque-off fails
    assert t.torque and t.state().torque and t.client._torque_enabled[t.motor_id]
    t.release()                                                        # the write raises: still on
    assert t.torque
    t.release()                                                        # taken at last
    assert not t.torque and not t.client._torque_enabled[t.motor_id]
    assert len([r for r in caplog.records if "torque-off write failed" in r.message]) == 1   # said once


def test_a_hot_or_faulted_motor_is_said_and_a_hot_one_holds_nothing(monkeypatch):
    """Nothing read the plate motor's temperature while hand runs hold it for minutes at a stop: a
    held move above MAX_HOLD_TEMP_C waits for it to cool (a move that releases still runs); a
    latched hardware error is said by name before anything is asked of the motor."""
    monkeypatch.setattr(tt, "HEALTH_EVERY_S", 0.0)                     # every reading fresh
    t = Turntable.open(cfg(), mock=True)
    t.home()
    s = t.state().as_dict()
    assert s["temperature_c"] == 35.0 and s["hardware_error"] == []
    t.client.temperature_c = 61.0
    assert t.state().temperature_c == 61.0
    with pytest.raises(TurntableError, match="turntable motor at 61 °C: let it cool"):
        t.move(30.0, hold=True)
    assert not t.torque and abs(t.angle() - 30.0) > 5.0                # nothing moved, torque off
    t.move(30.0)                                                       # released after: it runs
    t.client.temperature_c = 40.0
    t.client.latched_errors[t.motor_id] = 0x20
    assert t.state().hardware_error == ["overload"]
    with pytest.raises(TurntableError, match="hardware error: overload"):
        t.move(45.0)
    assert not t.torque


def test_a_stop_or_a_released_torque_mid_homing_measures_nothing(monkeypatch):
    """calibrate() took no abort, so an E-STOP did not end it; and a torque released from elsewhere
    (E-STOP's release, the watchdog) mid-homing let the goal run on while the plate stayed: that read
    as the hard stop, and the zero moved to wherever the plate happened to be."""
    import threading
    t = Turntable.open(cfg(), mock=True)
    t.home()
    zero = t.zero
    t.move(100.0)
    write = t.client.write_desired_pos

    def powered(ids, pos):                                             # a free motor does not follow its goal
        if t.client._torque_enabled[t.motor_id]:
            write(ids, pos)
    monkeypatch.setattr(t.client, "write_desired_pos", powered)
    ticks = []
    ramp_goal = t._goal

    def goal(rad):
        ticks.append(rad)
        if len(ticks) == 20:
            threading.Thread(target=t.release).start()                 # E-STOP's release, not under the lock
            time.sleep(0.05)
        ramp_goal(rad)
    monkeypatch.setattr(t, "_goal", goal)
    with pytest.raises(TurntableError, match="torque went off"):
        t.home()
    assert t.zero == zero and not t.torque
    ticks.clear()
    with pytest.raises(TurntableError, match="stopped"):
        t.calibrate(save=False, abort=lambda: len(ticks) > 10)
    assert t.zero == zero and len(ticks) <= 12 and not t.torque


def test_a_poll_reads_the_motor_s_health_at_most_every_few_seconds(monkeypatch):
    """state() read the temperature and hardware error on every poll (the page polls four times a
    second), holding the turntable's lock long enough for a move to find it busy."""
    t = Turntable.open(cfg(), mock=True)
    reads = []
    read = t.client.read_temperature
    monkeypatch.setattr(t.client, "read_temperature", lambda: (reads.append(1), read())[1])
    for _ in range(40):
        assert t.state().temperature_c == 35.0
    assert len(reads) <= 1
    t._health_at -= tt.HEALTH_EVERY_S                                  # 5 s later
    t.state()
    assert len(reads) <= 2 and reads


def test_torque_on_after_an_off_that_did_not_take_sends_the_cap_and_enable_again(monkeypatch):
    """A failed torque-off leaves the flag on; the next move then skipped the PWM cap and the
    enable as if the torque were known to be on. The motor may have reset (brown-out: PWM limit
    back to full, torque off), so they are sent again."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    set_torque, fail = t.client.set_torque_enabled, [1]
    monkeypatch.setattr(t.client, "set_torque_enabled",
                        lambda ids, on, *a, **k: list(ids) if not on and fail and fail.pop() else set_torque(ids, on, *a, **k))
    t.move(30.0)
    assert t.torque and t._off_failed
    t.client._torque_enabled[t.motor_id] = False                       # the motor reset meanwhile
    t.client.pwm_fraction[t.motor_id] = 1.0
    t.move(40.0, hold=True)
    assert t.client._torque_enabled[t.motor_id] and t.client.pwm_fraction[t.motor_id] == float(t.cfg["pwm"])
    assert abs(t.angle() - 40.0) < 0.5


def test_a_failed_position_read_is_never_taken_for_the_hard_stop(monkeypatch):
    """_ramp never looked at client.last_read_ok: a failed read returns the cached position (up to
    ~1 s old), the goal runs ahead of it, and homing took the lag for the hard stop, a zero several
    degrees off. Ticks of failed reads are not counted; a failed read at the stop measures nothing."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    zero = t.zero
    t.move(60.0)
    read, reads = t.client.read_position_velocity_current, []
    t.client.last_read_ok = True

    def flaky():
        reads.append(1)
        if 5 <= len(reads) < 20:                                       # a burst of failed reads: stale
            t.client.last_read_ok = False
            return stale
        t.client.last_read_ok = True
        return read()
    stale = read()
    monkeypatch.setattr(t.client, "read_position_velocity_current", flaky)
    t.home()
    assert abs(t.zero - zero) < np.radians(0.5)                         # the real stop, not the stale lag
    t.move(60.0)
    stalled, ramp = [], t._ramp

    def stale_at_the_stop():                                           # the stop's own read fails
        t.client.last_read_ok = not stalled
        return read()
    monkeypatch.setattr(t.client, "read_position_velocity_current", stale_at_the_stop)
    monkeypatch.setattr(t, "_ramp", lambda *a, **k: (r := ramp(*a, **k), stalled.append(r))[0])
    with pytest.raises(TurntableError, match="could not be read at the stop"):
        t.home()
    assert abs(t.zero - zero) < np.radians(0.5) and not t.torque


def _goals(t, monkeypatch):
    """Every goal the move writes, in plate degrees."""
    seen, write = [], t.client.write_desired_pos
    monkeypatch.setattr(t.client, "write_desired_pos", lambda ids, pos: (
        seen.append(float(np.degrees(pos[0] - t.zero) / t.ratio)), write(ids, pos))[1])
    return seen


def _down_then_up(goals, low, to):
    i = goals.index(min(goals))
    return (min(goals) == pytest.approx(low, abs=0.01) and goals[-1] == pytest.approx(to)
            and all(a > b for a, b in zip(goals[:i], goals[1:i + 1]))              # down to the low point
            and all(a < b for a, b in zip(goals[i:], goals[i + 1:])))              # then only up


def test_a_move_down_ends_turning_up(monkeypatch):
    """The gears' backlash: a plate that arrived turning down sat 0.6-0.7° further than one that
    arrived turning up, at the same motor angle. A move down goes OVERSHOOT_DEG below, then up."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.move(135.0, hold=True)
    goals = _goals(t, monkeypatch)
    s = t.move(90.0, hold=True)
    assert _down_then_up(goals, 90.0 - tt.OVERSHOOT_DEG, 90.0) and abs(s.angle - 90.0) < 0.1
    assert s.torque and t.torque                                               # the photo's hold still holds
    goals.clear()
    t.move(120.0)                                                              # a move up: one leg
    assert goals and all(a < b for a, b in zip(goals, goals[1:])) and goals[0] > 90.0
    assert not t.torque                                                        # hold_after_move: false


def test_a_held_plate_does_not_jiggle_a_released_one_does(monkeypatch):
    """Held since it arrived turning up, a move to where the plate is (the reading a count or two off
    its goal: 0.088° each) or just above needs no low point. Released (the torque off: the hand's
    cables or a hand may have turned it), homed or after a move that ended down, any target short
    of MIN_UP_DEG above it goes by the low point."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.move(120.0, hold=True)
    goals = _goals(t, monkeypatch)
    count = 2 * np.pi / 4096
    t.client._pos[t.motor_id] += 2 * count                                     # reads two counts high
    t.move(120.0, hold=True)
    t.move(120.0 - tt.DEAD_BAND_DEG / 2, hold=True)
    t.move(120.2, hold=True)
    assert goals and min(goals) > 120.0 - tt.DEAD_BAND_DEG
    t.release()
    goals.clear()
    t.move(120.2, hold=True)                                                   # released: up by too little
    assert _down_then_up(goals, 120.2 - tt.OVERSHOOT_DEG, 120.2)
    t.release()
    goals.clear()
    t.move(120.2 + tt.MIN_UP_DEG + 0.1, hold=True)                             # released, up by enough: one leg
    assert all(a < b for a, b in zip(goals, goals[1:]))
    goals.clear()
    t.move(100.0, hold=True, approach_up=False)                                # a step on the way: down, one leg
    assert all(a > b for a, b in zip(goals, goals[1:])) and not t._arrived_up
    goals.clear()
    t.move(100.0, hold=True)                                                   # it ended down: the low point
    assert _down_then_up(goals, 100.0 - tt.OVERSHOOT_DEG, 100.0) and t._arrived_up
    t.home(hold=True)
    assert not t._arrived_up


def test_near_the_hard_stop_the_low_point_stays_off_it(monkeypatch):
    """Never below LOW_FLOOR_DEG (not into the hard stop at the move's speed): a target under
    OVERSHOOT_DEG + the floor turns up only from the floor; 0° is reached turning down (as homing
    found it)."""
    floor = tt.LOW_FLOOR_DEG
    assert Turntable.low_point(90.0) == 90.0 - tt.OVERSHOOT_DEG
    assert Turntable.low_point(1.0) == floor
    assert Turntable.low_point(0.0) is None and Turntable.low_point(floor + tt.DEAD_BAND_DEG - 1e-9) is None
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.move(60.0)
    goals = _goals(t, monkeypatch)
    t.move(1.5)
    assert _down_then_up(goals, floor, 1.5) and abs(t.angle() - 1.5) < 0.1
    goals.clear()
    t.move(0.0)
    assert all(a > b for a, b in zip(goals, goals[1:])) and abs(t.angle()) < 0.1


def test_a_stop_in_the_first_leg_sends_no_second_one(monkeypatch):
    """E-STOP / Stop (the abort) while the plate turns down, or at the low point: the move ends there,
    torque off, nothing ever turns it up toward the target."""
    t = Turntable.open(cfg(), mock=True)
    t.home()
    for stop_at in (100.0, 90.0 - tt.OVERSHOOT_DEG + 0.01):                    # mid leg; at the low point
        t.move(135.0)
        goals = _goals(t, monkeypatch)
        with pytest.raises(TurntableError, match="stopped"):
            t.move(90.0, hold=True, abort=lambda: t.angle(cached=True) < stop_at)
        assert goals and all(a > b for a, b in zip(goals, goals[1:])) and not t.torque and not t.lock.locked()
        monkeypatch.undo()
    t.move(135.0)
    goals = _goals(t, monkeypatch)
    monkeypatch.setattr(t, "_reach", lambda goal: t.release())                 # E-STOP's own release
    with pytest.raises(TurntableError, match="torque went off on the way down"):
        t.move(90.0, hold=True)
    assert all(a > b for a, b in zip(goals, goals[1:])) and not t.torque


def test_the_low_point_waits_for_a_lagging_motor(monkeypatch):
    """The ramp's goal runs ahead of the motor (up to stall_lag_deg, more than OVERSHOOT_DEG): the
    last leg starts once the motor is at the low point, not from the lag."""
    monkeypatch.setattr(tt, "TICK_S", 0.001)
    t = Turntable.open(cfg(), mock=True)
    t.home()
    t.move(135.0)
    motor, lag, reaching = t._motor, [6], []

    def lagging():                                                              # behind for a few reads
        m = motor()
        if reaching and lag[0]:
            lag[0] -= 1
            return m + np.radians(2.0)
        return m
    reach = t._reach
    monkeypatch.setattr(t, "_reach", lambda goal: (reaching.append(1), reach(goal), reaching.clear()))
    monkeypatch.setattr(t, "_motor", lagging)
    t.move(90.0)
    assert lag[0] == 0 and abs(t.angle() - 90.0) < 0.1


def test_a_plate_that_stops_short_of_its_low_point(monkeypatch, caplog):
    """Under load (cable pull, droop near the PWM cap) the plate stopped at 179.03° on a dip toward
    177° for 180°, and the move failed though 0.97° is more than the backlash. Low enough: at least
    LOW_ENOUGH_DEG (backlash + margin) below the target. Not low enough: one deeper dip (2 x
    OVERSHOOT_DEG), then an error. How far short it stopped is said (a warning)."""
    import logging
    monkeypatch.setattr(tt, "LOW_WAIT_S", 0.05)
    monkeypatch.setattr(tt, "TICK_S", 0.001)
    caplog.set_level(logging.WARNING, logger=tt.__name__)
    t = Turntable.open(cfg(), mock=True)
    t.home()
    free = t.client._min_pos

    def case(stuck, freed_on_second_dip=False):
        t.move(135.0)
        t.client._min_pos = t.zero + np.radians(stuck)                       # it gets no lower than this
        goals, dip, dips = _goals(t, monkeypatch), t._dip, []

        def spy(*a):
            if dips and freed_on_second_dip:
                t.client._min_pos = free
            dips.append(a[1])
            return dip(*a)
        monkeypatch.setattr(t, "_dip", spy)
        caplog.clear()
        try:
            t.move(90.0, hold=True)
            return goals, dips, None
        except TurntableError as e:
            return goals, dips, e
        finally:
            monkeypatch.undo()
            monkeypatch.setattr(tt, "LOW_WAIT_S", 0.05)
            monkeypatch.setattr(tt, "TICK_S", 0.001)
            t.client._min_pos = free

    goals, dips, err = case(89.03)                                             # 0.97° below: low enough
    assert err is None and dips == [87.0] and abs(t.angle() - 90.0) < 0.1 and t.torque
    assert goals[-1] == pytest.approx(90.0) and goals[-2] < goals[-1]
    assert "stopped 2.03° short of its low point 87°" in caplog.text
    goals, dips, err = case(89.5, freed_on_second_dip=True)                    # 0.5°: short, then deeper
    assert err is None and dips == [87.0, 84.0] and abs(t.angle() - 90.0) < 0.1
    assert min(goals) == pytest.approx(84.0, abs=0.01) and goals[-1] == pytest.approx(90.0)
    assert caplog.text.count("short of its low point") == 1
    for stuck in (89.5, 90.2):                                                 # still stuck: an error
        goals, dips, err = case(stuck)
        assert err is not None and "did not get below 90° on the way down" in str(err)
        assert dips == [87.0, 84.0] and not t.torque and abs(t.angle() - stuck) < 0.01
        i = next(k for k, g in enumerate(goals) if g < 90.0)
        assert max(goals[i:]) < 90.0 + 0.3, "nothing turned it up toward the target"
        assert caplog.text.count("short of its low point") == 2
