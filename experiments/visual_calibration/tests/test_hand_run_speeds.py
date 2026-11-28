"""A hand run's own plate speed and wait and the hand's speed (config.yaml hand_study), asked of the
console with every move; the rig sweep and manual moves keep their own."""
import json

import pytest
import yaml

from hand_study import hw
from visual_calibration.rig_config import RigConfig, RigConfigError


def test_a_hand_run_asks_for_its_own_plate_speed_and_wait_and_moves_the_hand_at_its_speed(tmp_path, monkeypatch):
    from hand_study import collect
    calls, moves, at = [], [], [0.0]

    def console(path, body=None, timeout=120.0):
        calls.append((path, body))
        if path == hw.TT + "/move":
            at[0] = body["angle"]
        return {"angle": at[0], "torque": True, "busy": False}
    monkeypatch.setattr(hw, "call", console)
    monkeypatch.setattr(collect, "call", console)
    monkeypatch.setattr(hw.time, "sleep", lambda s: None)

    class Hand:
        target = None

        def __init__(self, stream):
            pass

        def torque(self, on):
            self.target = {} if on else None

        def guard(self):
            pass

        def move(self, q, speed=hw.RAMP_DEG_S):
            moves.append(speed)

        def sample(self):
            return {"temp_c": [34.0, None]}

    class Camera:
        names = ["a"]

        def shots(self):
            return {"a": b"jpg"}

        def close(self):
            pass
    monkeypatch.setattr(collect, "Camera", Camera)
    monkeypatch.setattr(collect, "Hand", Hand)
    monkeypatch.setattr(collect, "Stream", lambda: type("S", (), {"close": lambda self: None})())
    monkeypatch.setattr(collect, "SETTLE_S", 0.0)
    monkeypatch.setattr(collect, "PLATE_SETTLE_S", 0.0)
    session = tmp_path / "S01"
    session.mkdir()
    (session / "plan.json").write_text(json.dumps({"angles": [10.0], "calibration": "none",
                                                   "configs": [{"id": "c1", "q": {}, "via": [{}]}]}))
    collect.run(session, log=lambda *a: None)
    plate = [b for p, b in calls if p == hw.TT + "/move"]
    assert plate and all(b["speed_deg_s"] == 30.0 and b["settle_s"] == 0.0 and b["hold"] is True for b in plate)
    assert moves == [45.0, 45.0], "the approach and the pose at the hand run's 45°/s"
    calls.clear()
    hw.Turntable().move(20.0)                           # not a hand run: the console's own speed and wait
    assert all("speed_deg_s" not in b and "settle_s" not in b for p, b in calls if p == hw.TT + "/move")


def test_the_waits_before_photos_and_after_the_hand_stay():
    import importlib
    from hand_study import collect
    assert importlib.reload(collect).PLATE_SETTLE_S == 0.6 and collect.SETTLE_S == 1.0


def test_a_move_may_ask_for_its_own_plate_speed():
    from visual_calibration.turntable import MAX_SPEED_DEG_S, Turntable, TurntableError
    t = Turntable.open(RigConfig.load().raw["turntable"], mock=True)
    t.home()
    seen = []
    ramp = t._ramp
    t._ramp = lambda start, end, speed, stop_on_stall: seen.append(speed) or ramp(start, end, speed, stop_on_stall)
    t.move(40.0, speed_deg_s=30.0)
    t.move(60.0)
    assert seen == [30.0, float(t.cfg["speed_deg_s"])]
    with pytest.raises(TurntableError, match="plate speed"):
        t.move(80.0, speed_deg_s=MAX_SPEED_DEG_S + 1)
    t.close()


@pytest.mark.parametrize("bad", [{"plate_speed_deg_s": 80.0}, {"hand_speed_deg_s": 0}, {"plate_settle_s": -1},
                                 {"plate_speed_deg_s": True}])
def test_the_hand_run_speed_settings_are_checked(tmp_path, bad):
    import shutil
    from visual_calibration.rig_config import get_rig_path
    path = tmp_path / "rig"
    shutil.copytree(get_rig_path(), path)
    cfg = yaml.safe_load((path / "config.yaml").read_text())
    cfg["hand_study"].update(bad)
    (path / "config.yaml").write_text(yaml.safe_dump(cfg))
    with pytest.raises(RigConfigError, match=f"hand_study.{next(iter(bad))}"):
        RigConfig.load(path=str(path))
