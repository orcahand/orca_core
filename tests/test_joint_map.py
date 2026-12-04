"""The coupled hinge joint map: sensing and commanding agree, a commanded joint
reaches its angle without moving the others, each joint stays monotone in its
own motor, both directions are fast enough for the control loop, and the map
travels with the joint ranges (file and board) without breaking older readers."""

import dataclasses as dc
import os
import time

import numpy as np
import pytest
import yaml

from orca_core import MockOrcaHand, board_store, hand_store
from orca_core.joint_map import JointMap, JointMapError, from_ranges_doc
from tests._helpers import copy_model_config

import orca_core

FIXTURE = os.path.join(os.path.dirname(__file__), "fixtures", "joint_map_coupled_hinge.yaml")
MODEL = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", "orcahand-right", "config.yaml")


@pytest.fixture(scope="module")
def fixture():
    with open(FIXTURE) as f:
        return yaml.safe_load(f)


@pytest.fixture(scope="module")
def jmap(fixture):
    return JointMap.from_doc(fixture["joint_map"])


def _order(jm, fixture):
    return [jm.index[j] for j in fixture["joints"]]


def test_it_gives_the_angles_it_was_fitted_with(jmap, fixture):
    order = _order(jmap, fixture)
    for shares, angles in zip(fixture["shares"], fixture["angles"]):
        s = np.empty(len(order))
        s[order] = shares
        q = jmap.angles(s)
        np.testing.assert_allclose(q[order], angles, atol=1e-4)


def test_the_document_round_trips(jmap):
    again = JointMap.from_doc(jmap.doc)
    np.testing.assert_array_equal(again.lin, jmap.lin)
    np.testing.assert_array_equal(again.hinge, jmap.hinge)
    np.testing.assert_array_equal(again.knots, jmap.knots)
    np.testing.assert_array_equal(again.offsets, jmap.offsets)
    assert again.shape == jmap.shape


def test_commanding_inverts_sensing(jmap):
    rng = np.random.default_rng(0)
    for s in rng.uniform(-0.05, 1.05, size=(500, len(jmap.joints))):
        sol = jmap.shares(jmap.angles(s))
        assert sol.residual < 1e-6
        np.testing.assert_allclose(sol.shares, s, atol=1e-7)
        assert sol.steps <= 4


def test_a_commanded_joint_reaches_its_angle_and_the_others_hold(jmap):
    rng = np.random.default_rng(1)
    held = {j: float(v) for j, v in zip(jmap.joints, rng.uniform(0.3, 0.6, len(jmap.joints)))}
    before = jmap.angles_of(held)
    target = {"index_mcp": before["index_mcp"] + 15.0, "index_pip": before["index_pip"] - 10.0}
    shares = jmap.motor_shares(target, held)
    assert set(shares) == set(target)
    after = jmap.angles_of({**held, **shares})
    assert after["index_mcp"] == pytest.approx(target["index_mcp"], abs=1e-6)
    assert after["index_pip"] == pytest.approx(target["index_pip"], abs=1e-6)
    # Only the commanded motors moved: every other share is the one held.
    assert all(held[j] == v for j, v in {**held, **shares}.items() if j not in target)


def test_each_joint_is_monotone_in_its_own_motor(jmap):
    rng = np.random.default_rng(2)
    grid = np.linspace(-0.1, 1.1, 121)
    for base in rng.uniform(0.0, 1.0, size=(20, len(jmap.joints))):
        for i in range(len(jmap.joints)):
            S = np.repeat(base[None, :], len(grid), axis=0)
            S[:, i] = grid
            assert np.all(np.diff(jmap.angles(S)[:, i]) > 0)


def test_a_flat_or_unknown_map_is_refused(jmap):
    doc = jmap.doc
    bad = {**doc, "lin": {**doc["lin"], "index_mcp": {**doc["lin"]["index_mcp"], "index_mcp": 1.0}}}
    with pytest.raises(JointMapError, match="own slope"):
        JointMap.from_doc(bad)
    with pytest.raises(JointMapError, match="format"):
        JointMap.from_doc({**doc, "format": 2})
    with pytest.raises(JointMapError, match="not joints of this hand"):
        JointMap.from_doc(doc, joint_ids=["index_mcp"])
    nan = {**doc, "offsets": {**doc["offsets"], "wrist": float("nan")}}
    with pytest.raises(JointMapError, match="finite"):
        JointMap.from_doc(nan)
    # In a ranges document a bad map is dropped (straight lines), never raised.
    assert from_ranges_doc({"joint_roms": {}, "joint_map": {**doc, "format": 2}}, jmap.joints) is None


def test_a_linear_map_is_the_ranges_lines():
    jm = JointMap.linear({"index_mcp": [-20.0, 100.0]}, {"index_mcp": 0.2})
    assert jm.is_linear()
    assert jm.angles(np.array([0.0]))[0] == pytest.approx(-20.0)
    assert jm.angles(np.array([1.0]))[0] == pytest.approx(100.0)


def test_both_directions_are_fast(jmap):
    s = np.full(len(jmap.joints), 0.4)
    q = jmap.angles(s + 0.2)
    n = 2000
    t = time.perf_counter()
    for _ in range(n):
        jmap.angles(s)
    forward = (time.perf_counter() - t) / n
    t = time.perf_counter()
    for _ in range(n // 4):
        jmap.shares(q, start=s)
    inverse = (time.perf_counter() - t) / (n // 4)
    # Measured ~3 us and ~40 us on an M-series Mac; generous bounds for a loaded CI box.
    assert forward < 200e-6
    assert inverse < 2e-3


# --- with the joint ranges: file and board ------------------------------------------


def _ranges(jmap):
    roms = {j: [float(jmap.offsets[i] - jmap.knots[i] * jmap.lin[i, i]),
                float(jmap.offsets[i] + (1 - jmap.knots[i]) * jmap.lin[i, i])] for i, j in enumerate(jmap.joints)}
    return {"measured_at": "2026-12-01T06:00:00Z", "source": "camera rig", "joint_roms": roms,
            "joint_map": jmap.doc}


def test_the_board_store_carries_it_exactly(jmap):
    ranges = _ranges(jmap)
    blob = board_store.pack({"calibrated": True}, joint_ranges=ranges)
    back = board_store.unpack(blob).joint_ranges
    assert back["joint_roms"] == ranges["joint_roms"]
    assert back["joint_map"] == ranges["joint_map"]
    plain = board_store.pack({"calibrated": True}, joint_ranges={**ranges, "joint_map": None})
    # A 17-joint map costs under 2 kB of the 16 kB slot.
    assert 0 < len(blob) - len(plain) < 2048
    assert "joint_map" not in board_store.unpack(plain).joint_ranges


def test_an_older_reader_skips_it(jmap, monkeypatch):
    blob = board_store.pack({"calibrated": True}, joint_ranges=_ranges(jmap))
    monkeypatch.setattr(board_store, "_DECODED", board_store._DECODED - {board_store.SEC_JOINT_MAP})
    store = board_store.unpack(blob)
    assert "joint_map" not in store.joint_ranges
    assert store.joint_ranges["joint_roms"] == _ranges(jmap)["joint_roms"]


def test_an_unreadable_map_section_keeps_the_ranges(jmap):
    blob = bytearray(board_store.pack({"calibrated": True}, joint_ranges=_ranges(jmap)))
    # Find section 18 and make its format byte one no reader knows, then fix the CRC.
    offset, payload = board_store.HEADER_BYTES, bytes(blob[board_store.HEADER_BYTES:])
    cursor = 0
    while payload[cursor] != board_store.SEC_JOINT_MAP:
        cursor += 4 + int.from_bytes(payload[cursor + 2:cursor + 4], "little")
    blob[offset + cursor + 4] = 9
    crc = board_store.crc16(bytes(blob[:board_store.HEADER_BYTES - 2]) + bytes(blob[board_store.HEADER_BYTES:]))
    blob[board_store.HEADER_BYTES - 2:board_store.HEADER_BYTES] = crc.to_bytes(2, "little")
    store = board_store.unpack(bytes(blob))
    assert "joint_map" not in store.joint_ranges
    assert store.joint_ranges["joint_roms"] == _ranges(jmap)["joint_roms"]


def test_the_hand_senses_and_commands_through_it(jmap, tmp_path):
    folder = tmp_path / "orcahand-right"
    folder.mkdir()
    copy_model_config(MODEL, folder / "config.yaml")
    mock_folder = hand_store._mock_hand_dir(hand_store._mock_hand_id("orcahand-right"))
    ranges = _ranges(jmap)
    hand_store.write_joint_ranges(mock_folder, ranges["joint_roms"], source="camera rig",
                                  measured_at=ranges["measured_at"], joint_map=ranges["joint_map"])
    hand = MockOrcaHand(config_path=str(folder / "config.yaml"))
    ok, msg = hand.connect()
    assert ok, msg
    assert hand.joint_map is not None
    assert hand.joint_ranges_info["map"] == "coupled-hinge"
    assert hand.joint_ranges_info["map_joints"] == sorted(jmap.joints)

    target = {"index_mcp": 40.0, "index_pip": 30.0, "middle_mcp": 55.0, "thumb_mcp": 20.0, "wrist": -10.0}
    motor = hand._joint_to_motor_pos(target)
    assert all(m is not None for m, mid in zip(motor, hand.config.motor_ids)
               if hand.config.motor_to_joint_dict[mid] in target)
    # Uncommanded motors are not written; read back with them where they were held (their knots).
    full = np.array([m if m is not None else np.nan for m in motor])
    shares = dict(hand._commanded_shares)
    for mid, m in zip(hand.config.motor_ids, full):
        joint = hand.config.motor_to_joint_dict[mid]
        if np.isnan(m):
            # The motor a held share means.
            lo, hi = hand.effective_joint_roms_dict[joint]
            s = shares.get(joint, jmap.knots[jmap.index[joint]])
            inverted = hand.config.joint_inversion_dict.get(joint, False)
            d = ((1 - s) if inverted else s) * (hi - lo) * hand.calibration.joint_to_motor_ratios_dict[mid]
            full[hand.config.motor_id_to_idx_dict[mid]] = (hand.motor_limits_dict[mid][0] + d
                                                            + hand._wrap_offsets_dict.get(mid, 0.0))
    angles = hand._motor_to_joint_pos(full)
    for j, q in target.items():
        assert angles[j] == pytest.approx(q, abs=1e-6)


def test_without_a_map_the_hand_is_linear_as_before(tmp_path):
    folder = tmp_path / "orcahand-right"
    folder.mkdir()
    copy_model_config(MODEL, folder / "config.yaml")
    hand = MockOrcaHand(config_path=str(folder / "config.yaml"))
    ok, msg = hand.connect()
    assert ok, msg
    assert hand.joint_map is None
    assert "map" not in hand.joint_ranges_info
    motor = hand._joint_to_motor_pos({"index_mcp": 30.0})
    mid = hand.config.joint_to_motor_map["index_mcp"]
    lo, _ = hand.effective_joint_roms_dict["index_mcp"]
    inverted = hand.config.joint_inversion_dict.get("index_mcp", False)
    hi = hand.effective_joint_roms_dict["index_mcp"][1]
    d = ((hi - 30.0) if inverted else (30.0 - lo)) * hand.calibration.joint_to_motor_ratios_dict[mid]
    expect = hand.motor_limits_dict[mid][0] + d + hand._wrap_offsets_dict.get(mid, 0.0)
    assert motor[hand.config.motor_id_to_idx_dict[mid]] == pytest.approx(expect)


def test_the_joint_loop_feed_forward_follows_it(jmap, tmp_path):
    """The loop's vectorised joint->motor agrees with the hand's through the map."""
    from orca_core.control import JointController, JointLoopThread
    from tests._loop_helpers import StaticEncoderSource, encoder_reading_from_joint_angles, make_calibrated_hand

    config = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", "orcahand-joint-right", "config.yaml")
    copy_model_config(config, tmp_path / "config.yaml")
    hand = make_calibrated_hand(str(tmp_path / "config.yaml"))
    try:
        hand._joint_map = JointMap.from_doc(jmap.doc, hand.config.joint_ids)
        joints = hand._encoder_backed_joints()
        encoder = StaticEncoderSource(encoder_reading_from_joint_angles(hand, {j: 0.0 for j in joints}))
        loop = JointLoopThread(hand, encoder, JointController(num_joints=len(joints)), target_hz=100)
        loop.prime_for_step()
        assert loop._map_joints
        target = {j: [12.0, -4.0, 33.0][i % 3] for i, j in enumerate(joints)}
        # The loop first brings a target to what the map reaches (as the hand's clip does).
        aimed = loop._reachable(np.array([target[j] for j in loop._joint_names]))
        looped = loop._joint_to_motor_pos(aimed)
        direct = hand._joint_to_motor_pos(target)
        for i, mid in enumerate(loop._motor_ids):
            assert looped[i] == pytest.approx(direct[hand.config.motor_id_to_idx_dict[mid]], abs=1e-9)
    finally:
        hand.disconnect()


def test_commanded_motors_stay_within_their_travel(jmap):
    """Targets inside the ranges never put a motor past its calibrated travel, whatever the coupling
    (the straight line puts a range end exactly on its motor limit)."""
    rng = np.random.default_rng(6)
    ends = {j: (float(jmap.angles(np.where(np.arange(len(jmap.joints)) == i, 0.0, jmap.knots))[i]),
                float(jmap.angles(np.where(np.arange(len(jmap.joints)) == i, 1.0, jmap.knots))[i]))
            for i, j in enumerate(jmap.joints)}
    for _ in range(300):
        held = {j: float(v) for j, v in zip(jmap.joints, rng.uniform(0, 1, len(jmap.joints)))}
        names = rng.choice(jmap.joints, size=3, replace=False)
        targets = {j: ends[j][rng.integers(2)] for j in names}
        shares = jmap.motor_shares(targets, held)
        assert all(-1e-9 <= s <= 1 + 1e-9 for s in shares.values())
    # A bound past the travel (a target past the range) is honoured as given.
    held = {j: float(k) for j, k in zip(jmap.joints, jmap.knots)}
    far = jmap.motor_shares({"index_mcp": ends["index_mcp"][1] + 30.0}, held, {"index_mcp": (0.0, 1.3)})
    assert 1.0 < far["index_mcp"] <= 1.3


def test_a_target_that_is_not_a_number_is_not_commanded(jmap):
    held = {j: float(k) for j, k in zip(jmap.joints, jmap.knots)}
    shares = jmap.motor_shares({"ring_mcp": float("nan"), "index_mcp": 30.0}, held)
    assert set(shares) == {"index_mcp"}
    assert jmap.angles_of({**held, **shares})["index_mcp"] == pytest.approx(30.0, abs=1e-6)


def test_a_malformed_map_is_left_off_the_board_not_the_store(jmap):
    ranges = _ranges(jmap)
    bad = {**ranges["joint_map"], "offsets": {k: v for k, v in ranges["joint_map"]["offsets"].items() if k != "index_pip"}}
    blob = board_store.pack({"calibrated": True}, joint_ranges={**ranges, "joint_map": bad})
    store = board_store.unpack(blob)
    assert store.joint_ranges["joint_roms"] == ranges["joint_roms"] and "joint_map" not in store.joint_ranges


def _hand_with_map(jmap, tmp_path):
    folder = tmp_path / "orcahand-right"
    folder.mkdir()
    copy_model_config(MODEL, folder / "config.yaml")
    mock_folder = hand_store._mock_hand_dir(hand_store._mock_hand_id("orcahand-right"))
    ranges = _ranges(jmap)
    hand_store.write_joint_ranges(mock_folder, ranges["joint_roms"], source="camera rig",
                                  measured_at=ranges["measured_at"], joint_map=ranges["joint_map"])
    hand = MockOrcaHand(config_path=str(folder / "config.yaml"))
    ok, msg = hand.connect()
    assert ok, msg
    assert hand.joint_map is not None
    return hand


def _share_of_motor(hand, joint, motor):
    mid = hand.config.joint_to_motor_map[joint]
    lo, hi = hand.motor_limits_dict[mid]
    t = (motor - hand._wrap_offsets_dict.get(mid, 0.0) - lo) / (hi - lo)
    return 1.0 - t if hand.config.joint_inversion_dict.get(joint, False) else t


def test_each_range_end_stays_within_the_motor_travel_wherever_the_others_are(jmap, tmp_path):
    """Commanding a joint to either end of its range in force, with every other joint's motor
    anywhere in its travel, never puts a motor past its calibrated travel; the wrist included."""
    hand = _hand_with_map(jmap, tmp_path)
    try:
        rng = np.random.default_rng(7)
        roms = hand.effective_joint_roms_dict
        for _ in range(40):
            hand._commanded_shares = {j: float(v) for j, v in zip(jmap.joints, rng.uniform(0, 1, len(jmap.joints)))}
            for joint in jmap.joints:
                for end in roms[joint]:
                    motor = hand._joint_to_motor_pos({joint: end})
                    s = _share_of_motor(hand, joint, motor[hand.config.motor_id_to_idx_dict[
                        hand.config.joint_to_motor_map[joint]]])
                    assert -1e-9 <= s <= 1 + 1e-9, (joint, end, s)
            # All joints at once, each at a random end.
            target = {j: roms[j][rng.integers(2)] for j in jmap.joints}
            motor = hand._joint_to_motor_pos(target)
            for j in jmap.joints:
                s = _share_of_motor(hand, j, motor[hand.config.motor_id_to_idx_dict[hand.config.joint_to_motor_map[j]]])
                assert -1e-9 <= s <= 1 + 1e-9, (j, s)
    finally:
        hand.disconnect()


def test_translating_changes_nothing_and_commanding_records_the_shares(jmap, tmp_path):
    hand = _hand_with_map(jmap, tmp_path)
    try:
        before = dict(hand._commanded_shares)
        hand._joint_to_motor_pos({"index_mcp": 40.0})
        hand._motor_to_joint_pos(np.zeros(len(hand.config.motor_ids)))
        hand.get_joint_position()
        assert hand._commanded_shares == before
        from orca_core import OrcaJointPositions
        hand._set_joint_positions(OrcaJointPositions({"index_mcp": 40.0}))
        # Commanding records every joint: the one sent, and the others where they were read.
        assert set(hand._commanded_shares) == set(jmap.joints)
        assert jmap.angles_of(hand._commanded_shares)["index_mcp"] == pytest.approx(40.0, abs=1e-6)
    finally:
        hand.disconnect()


def test_a_map_that_cannot_be_inverted_is_refused(jmap):
    doc = jmap.doc
    strong = {**doc, "lin": {j: {p: (w if p == j else 4.0 * w) for p, w in row.items()} for j, row in doc["lin"].items()}}
    with pytest.raises(JointMapError, match="too strong to invert"):
        JointMap.from_doc(strong)
    assert jmap.coupling() < 0.9


def test_a_truncated_map_section_keeps_the_ranges(jmap):
    ranges = _ranges(jmap)
    blob = bytearray(board_store.pack({"calibrated": True}, joint_ranges=ranges))
    payload = bytes(blob[board_store.HEADER_BYTES:])
    cursor = 0
    while payload[cursor] != board_store.SEC_JOINT_MAP:
        cursor += 4 + int.from_bytes(payload[cursor + 2:cursor + 4], "little")
    body_len = int.from_bytes(payload[cursor + 2:cursor + 4], "little")
    cut = 37                                           # mid-record: the section claims what is not there
    new_payload = payload[:cursor + 2] + (body_len - cut).to_bytes(2, "little") \
        + payload[cursor + 4:cursor + 4 + body_len - cut] + payload[cursor + 4 + body_len:]
    header = bytearray(blob[:board_store.HEADER_BYTES])
    header[12:14] = len(new_payload).to_bytes(2, "little")
    crc = board_store.crc16(bytes(header[:board_store.HEADER_BYTES - 2]) + new_payload)
    header[board_store.HEADER_BYTES - 2:] = crc.to_bytes(2, "little")
    store = board_store.unpack(bytes(header) + new_payload)
    assert store.joint_ranges["joint_roms"] == ranges["joint_roms"]
    assert "joint_map" not in store.joint_ranges


# --- the bounded inverse: the box answer, continuous, and calm in a loop -------------------------


def _box_reference(jm, targets, start, free, iters=20000):
    """The box-constrained answer, written out plainly: projected nonlinear Jacobi (each free share
    set where its own piecewise line meets its target, the others as they are, then put within
    0..1), a contraction while the coupling is inside MAX_COUPLING."""
    s = np.clip(np.array(start, float), 0.0, 1.0)
    own_lin, own_hinge = np.diag(jm.lin), np.diag(jm.hinge)
    for _ in range(iters):
        x = s - jm.knots
        rest = jm.angles(s) - (own_lin * x + own_hinge * np.minimum(x, 0.0))
        want = targets - rest
        x_new = np.where(want >= 0.0, want / own_lin, want / (own_lin + own_hinge))
        new = np.where(free, np.clip(jm.knots + x_new, 0.0, 1.0), s)
        if np.max(np.abs(new - s)) < 1e-13:
            break
        s = new
    return new


def test_the_bounded_inverse_is_the_box_answer(jmap):
    rng = np.random.default_rng(9)
    n = len(jmap.joints)
    lo = np.array([jmap.angles(np.where(np.arange(n) == i, 0.0, jmap.knots))[i] for i in range(n)])
    hi = np.array([jmap.angles(np.where(np.arange(n) == i, 1.0, jmap.knots))[i] for i in range(n)])
    for _ in range(400):
        held = rng.uniform(0, 1, n)
        free = np.zeros(n, bool)
        free[rng.choice(n, rng.choice([1, 2, 3, 5, 8, n]), replace=False)] = True
        u = rng.uniform(-0.1, 1.1, n)
        u = np.where(rng.random(n) < 0.4, np.round(u), u)            # many at a range end
        q = jmap.angles(held)
        q[free] = (lo + u * (hi - lo))[free]
        got = jmap.shares(q, start=held, free=free, lower=np.zeros(n), upper=np.ones(n)).shares
        want = _box_reference(jmap, q, held, free)
        np.testing.assert_allclose(got, want, atol=1e-7)


def test_the_bounded_inverse_moves_continuously(jmap):
    """Along a slow path of targets, through and past the stops, the shares never jump."""
    rng = np.random.default_rng(10)
    n = len(jmap.joints)
    for _ in range(20):
        a, b = jmap.angles(rng.uniform(-0.3, 1.3, n)), jmap.angles(rng.uniform(-0.3, 1.3, n))
        prev = None
        for t in np.linspace(0.0, 1.0, 400):
            q = a + t * (b - a)
            s = jmap.shares(q, start=prev, lower=np.zeros(n), upper=np.ones(n)).shares
            if prev is not None:
                step = np.max(np.abs(q - (a + (t - 1 / 399) * (b - a))))
                # Lipschitz: own slopes >= 30 deg/share, coupling margin 0.6 -> well under 0.1 share/deg.
                assert np.max(np.abs(s - prev)) <= 0.1 * step + 1e-9
            prev = s


def _loop_with_map(jmap, tmp_path, with_encoder=False, control_mode=None, capped=True):
    """A JointLoopThread on a calibrated mock hand whose plant is the map itself: the motors follow
    the shares sent with a first-order lag (``plant["frozen"]``: joints held still)."""
    from orca_core.control import JointController, JointLoopThread
    from tests._loop_helpers import StaticEncoderSource, encoder_reading_from_joint_angles, make_calibrated_hand
    config = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", "orcahand-joint-right", "config.yaml")
    copy_model_config(config, tmp_path / "config.yaml")
    hand = make_calibrated_hand(str(tmp_path / "config.yaml"))
    if control_mode is not None:
        hand._config = dc.replace(hand.config, control_mode=control_mode)
    hand._joint_map = JointMap.from_doc(jmap.doc, hand.config.joint_ids)
    if capped:                     # as init_joints leaves the motors: current-capped fingers
        hand.set_control_mode("current_based_position")
        hand.set_max_current(300)
    joints = hand._encoder_backed_joints()
    plant = {"s": jmap.knots.copy(), "frozen": {}, "offset": {}}

    def sense():
        q = jmap.angles(plant["s"])
        return encoder_reading_from_joint_angles(
            hand, {j: float(q[jmap.index[j]] + plant["offset"].get(j, 0.0)) for j in joints})
    plant["sense"] = sense
    encoder = StaticEncoderSource(sense())
    from orca_core.control.constants import DEFAULT_CORRECTION_MAX_DEG, DEFAULT_KI, DEFAULT_KP
    controller = JointController(num_joints=len(joints))
    controller.set_gains(DEFAULT_KP, DEFAULT_KI, DEFAULT_CORRECTION_MAX_DEG)
    loop = JointLoopThread(hand, encoder, controller, target_hz=200)
    loop.prime_for_step()
    loop._motor_bias[:] = 0.0          # the plant is the map itself: motors where they are sent

    def step(dt=0.005, lag=0.05):
        loop.step_once(dt)
        sent = hand._commanded_shares
        target = np.array([sent.get(j, plant["s"][i]) for i, j in enumerate(jmap.joints)])
        plant["s"] = plant["s"] + (np.clip(target, -0.2, 1.2) - plant["s"]) * min(1.0, dt / lag)
        for j, v in plant["frozen"].items():
            plant["s"][jmap.index[j]] = v
        for j, v in plant.get("cap", {}).items():
            plant["s"][jmap.index[j]] = min(plant["s"][jmap.index[j]], v)
        encoder.set_reading(sense())
    if with_encoder:
        return hand, loop, plant, step, encoder
    return hand, loop, plant, step


def test_the_loop_is_calm_at_an_unreachable_target_and_does_not_wind_up(jmap, tmp_path):
    """A loop joint held at a target past what its motor's travel reaches settles at its stop
    without chattering, and leaves it as fast as from a reachable target (no banked integral):
    the loop aims at what the map reaches."""
    hand, loop, plant, step = _loop_with_map(jmap, tmp_path)
    try:
        j = next(x for x in loop.joint_names if x.endswith("_pip"))
        i_loop, i_map = loop.joint_names.index(j), jmap.index[j]
        lo_angle = float(jmap.angles(np.where(np.arange(len(jmap.joints)) == i_map, 0.0, plant["s"]))[i_map])

        def settle_after(target_first):
            loop.set_target({j: target_first})
            shares = []
            for _ in range(400):                                    # 2 s at the first target
                step()
                shares.append(plant["s"][i_map])
            wander = float(np.ptp(shares[200:]))                    # over the second second
            loop.set_target({j: lo_angle + 15.0})
            for k in range(400):
                step()
                if abs(jmap.angles(plant["s"])[i_map] - (lo_angle + 15.0)) < 0.5:
                    return wander, k * 0.005
            return wander, None

        wander_out, t_out = settle_after(lo_angle - 12.0)           # unreachable: past the stop
        assert wander_out < 0.005, wander_out                       # settled, no chatter
        wander_in, t_in = settle_after(lo_angle + 2.0)              # reachable
        assert wander_in < 0.005, wander_in
        assert t_out is not None and t_in is not None
        assert t_out <= t_in + 0.15, (t_out, t_in)
        assert not loop._controller._integral_held[i_loop]
    finally:
        hand.disconnect()


def test_a_partial_command_holds_the_other_motors_where_they_were_sent(jmap, tmp_path):
    hand = _hand_with_map(jmap, tmp_path)
    try:
        # A pose set at the motor level (not through the map), then one joint commanded.
        rng = np.random.default_rng(11)
        hand._compute_wrap_offsets_dict()
        pos = []
        for mid in hand.config.motor_ids:
            lo, hi = hand.motor_limits_dict[mid]
            pos.append(lo + rng.uniform(0.2, 0.8) * (hi - lo) + hand._wrap_offsets_dict.get(mid, 0.0))
        hand._set_motor_pos(np.array(pos))
        from orca_core import OrcaJointPositions
        hand._set_joint_positions(OrcaJointPositions({"index_mcp": 45.0}))
        written = np.array(hand.get_motor_pos())
        assert hand._motor_to_joint_pos(written)["index_mcp"] == pytest.approx(45.0, abs=1e-3)
        # ... and the loop's held shares follow motor writes too (write_motor_pos).
        mid = hand.config.joint_to_motor_map["index_pip"]
        lo, hi = hand.motor_limits_dict[mid]
        hand.write_motor_pos([mid], [lo + 0.3 * (hi - lo) + hand._wrap_offsets_dict.get(mid, 0.0)])
        assert _share_of_motor(hand, "index_pip", lo + 0.3 * (hi - lo) + hand._wrap_offsets_dict.get(mid, 0.0)) \
            == pytest.approx(hand._commanded_shares["index_pip"])
    finally:
        hand.disconnect()


def test_a_target_that_is_not_a_number_is_left_out_by_the_clamp(tmp_path):
    from orca_core import OrcaJointPositions
    folder = tmp_path / "orcahand-right"
    folder.mkdir()
    copy_model_config(MODEL, folder / "config.yaml")
    hand = MockOrcaHand(config_path=str(folder / "config.yaml"))
    clamped = hand.config.clamp_joint_positions(OrcaJointPositions({"index_mcp": float("nan"), "index_pip": 500.0}))
    assert clamped.as_dict() == {"index_pip": hand.config.joint_roms_dict["index_pip"][1]}


def test_the_first_command_holds_the_others_where_they_sit(jmap, tmp_path):
    """Fresh connect, nothing sent yet: the joints not commanded are held where the motors read,
    not at rest."""
    hand = _hand_with_map(jmap, tmp_path)
    try:
        hand._compute_wrap_offsets_dict()
        rng = np.random.default_rng(12)
        pos = np.array([lo + rng.uniform(0.2, 0.8) * (hi - lo) + hand._wrap_offsets_dict.get(mid, 0.0)
                        for mid in hand.config.motor_ids
                        for lo, hi in [hand.motor_limits_dict[mid]]])
        hand._motor_client.write_desired_pos(list(hand.config.motor_ids), pos)   # behind the hand's back
        hand._commanded_shares = {}
        from orca_core import OrcaJointPositions
        hand._set_joint_positions(OrcaJointPositions({"index_mcp": 45.0}))
        assert hand._motor_to_joint_pos(np.array(hand.get_motor_pos()))["index_mcp"] == pytest.approx(45.0, abs=1e-3)
    finally:
        hand.disconnect()


def test_a_finger_correction_may_over_travel_and_the_wrist_stays_bounded(jmap, tmp_path):
    """The loop's correction on top of a reachable target may take a finger's motor past its stop
    (tendon stretch, as before the map); the wrist's stays within its travel plus the wrist margin,
    and is marked so its integral is held."""
    from orca_core.control.constants import WRIST_MOTOR_TARGET_MARGIN_DEG
    hand, loop, plant, step = _loop_with_map(jmap, tmp_path)
    try:
        names = loop.joint_names
        hi_end = {j: float(jmap.angles(np.where(np.arange(len(jmap.joints)) == jmap.index[j], 1.0, plant["s"]))[jmap.index[j]])
                  for j in names}
        now = jmap.angles(plant["s"])
        hand._commanded_shares = {k: float(plant["s"][jmap.index[k]]) for k in jmap.joints}
        for i, j in enumerate(names):
            # This joint aimed far past its top, the others held where they are: the loop aims it
            # at the top it reaches (its motor on its stop); then a +10 deg correction on top.
            target = np.array([now[jmap.index[k]] for k in names])
            target[i] = hi_end[j] + 60.0
            aimed = loop._reachable(target)
            assert aimed[i] < target[i] - 30.0, j
            correction = np.zeros(len(names))
            correction[i] = 10.0
            motors = loop._joint_to_motor_pos(aimed, correction)
            span = loop._joint_rom_upper[i] - loop._joint_rom_lower[i]
            along = (motors[i] - loop._wrap_offsets[i] - loop._motor_limits_lower[i]) / loop._joint_to_motor_ratios[i] / span
            share = 1.0 - along if loop._joint_inversion_mask[i] else along
            if j == "wrist":
                margin = WRIST_MOTOR_TARGET_MARGIN_DEG / span
                assert share == pytest.approx(1.0 + margin, abs=1e-6)
                assert loop._map_pinned[i] == 1.0            # held upward only
            else:
                # Past its stop, but no further than the straight line's correction would take it.
                cmax = loop._controller.get_gains()["correction_max_deg"][i]
                assert 1.02 < share <= 1.0 + cmax / span + 1e-9, (j, share)
                assert loop._map_pinned[i] >= 0
    finally:
        hand.disconnect()


# --- review 3: every watchdog tier bounded, directional integral hold, seeding, bumpless start --


def test_the_hold_base_tier_sends_the_reachable_target_within_travel(jmap, tmp_path):
    """Encoder stale (hold-base tier, then e-stop): no correction, and the target goes out as the
    map reaches it with every motor within its travel, like the straight line at a range end."""
    hand, loop, plant, step, encoder = _loop_with_map(jmap, tmp_path, with_encoder=True)
    try:
        names = loop.joint_names
        far = {j: hand.effective_joint_roms_dict[j][0] - 20.0 for j in names}       # past every low end
        loop.set_target(far)
        for _ in range(200):
            step()
        encoder.freshness_ms = 300.0
        loop.step_once(0.005)
        assert loop.get_stats()["cycles_held_base"] == 1
        for j in names:
            assert -1e-9 <= hand._commanded_shares[j] <= 1 + 1e-9, (j, hand._commanded_shares[j])
    finally:
        hand.disconnect()


def test_the_wrist_held_on_its_bound_can_still_unwind(jmap, tmp_path):
    """The integral is held only in the direction that pushes into the bound. A wrist blocked
    for a while (integral banked), then aimed near its top with a hard stop at the end of its
    travel, comes back to its target; held both ways it would stay commanded at travel + margin
    and sit past its target for good (the wrist motor has no current cap)."""
    hand, loop, plant, step, encoder = _loop_with_map(jmap, tmp_path, with_encoder=True)
    try:
        iw = jmap.index["wrist"]

        def wrist_at(share):
            s = plant["s"].copy()
            s[iw] = share
            return float(jmap.angles(s)[iw])
        loop.set_target({"wrist": wrist_at(0.6)})
        plant["frozen"] = {"wrist": 0.57}                                # blocked: integral banks
        for _ in range(1000):
            step()
        plant["frozen"] = {}
        plant["cap"] = {"wrist": 1.0}                                    # the hard stop
        target = wrist_at(0.945)
        loop.set_target({"wrist": target})
        for _ in range(2000):                                            # 10 s
            step()
        assert abs(jmap.angles(plant["s"])[iw] - target) < 0.5
        assert hand._commanded_shares["wrist"] < 1.0
    finally:
        hand.disconnect()


def test_hold_integral_lets_the_other_direction_integrate():
    from orca_core.control import JointController
    c = JointController(num_joints=1)
    c.set_gains(0.1, 1.0, 50.0)
    c.hold_integral(np.array([1.0]))                  # held upward
    c.step(np.array([5.0]), np.zeros(1), 0.01)
    assert c.get_state()["ierr_deg"][0] == 0.0
    c.step(np.array([-5.0]), np.zeros(1), 0.01)       # error the other way: integrates
    assert c.get_state()["ierr_deg"][0] < 0.0


def test_without_current_capped_fingers_the_loop_keeps_them_within_travel(jmap, tmp_path):
    hand, loop, plant, step, encoder = _loop_with_map(jmap, tmp_path, with_encoder=True, capped=False)
    try:
        names = loop.joint_names
        aimed = loop._reachable(np.array([hand.effective_joint_roms_dict[j][1] + 30.0 for j in names]))
        motors = loop._joint_to_motor_pos(aimed, np.full(len(names), 15.0))
        hand._note_motor_targets(dict(zip(loop._motor_ids, motors)))
        for j in names:
            if j != "wrist":
                assert hand._commanded_shares[j] <= 1 + 1e-9, j
    finally:
        hand.disconnect()


def test_the_loop_starts_without_a_lurch_where_the_map_cannot_reach(jmap, tmp_path):
    """Measured pose 2 deg beyond what the map reaches: the first cycle moves the motors only by
    the controller's first proportional step, the bias having come from the same aimed solve."""
    hand, loop, plant, step, encoder = _loop_with_map(jmap, tmp_path, with_encoder=True)
    try:
        plant["s"] = np.zeros(len(jmap.joints))
        plant["offset"] = {j: -2.0 for j in loop.joint_names}
        hand._commanded_shares = {j: 0.0 for j in jmap.joints}
        encoder.set_reading(plant["sense"]())
        loop.prime_for_step()
        before = np.array(hand.get_motor_pos())
        loop.step_once(0.005)
        moved = np.array(hand.get_motor_pos()) - before
        kp = loop._controller.get_gains()["Kp"]
        for k, j in enumerate(loop.joint_names):
            idx = hand.config.motor_id_to_idx_dict[loop._motor_ids[k]]
            deg = abs(moved[idx] / loop._joint_to_motor_ratios[k])
            assert deg <= kp[k] * 2.0 * 3.0 + 0.2, (j, deg)              # a few times Kp * 2 deg at most
    finally:
        hand.disconnect()


class _FlakyReads:
    """Motor client wrapper whose reads fail (last_read_ok False, zeros) until told otherwise."""

    def __init__(self, client):
        self._client, self.ok, self.reads = client, False, 0

    def __getattr__(self, name):
        return getattr(self._client, name)

    @property
    def last_read_ok(self):
        return self.ok

    def read_position_velocity_current(self):
        self.reads += 1
        got = self._client.read_position_velocity_current()
        if not self.ok:
            return type(got)(*(np.zeros_like(np.asarray(v)) if isinstance(v, np.ndarray) else v for v in got)) \
                if isinstance(got, tuple) else got
        return got


def test_a_failed_read_never_seeds_and_a_coupled_command_is_refused(jmap, tmp_path, monkeypatch):
    """A read the bus did not answer seeds nothing. A command whose joints are coupled to a joint
    still unknown then raises instead of solving against a guess (nothing is written); a joint
    coupled to none (the wrist) is still commanded; once the bus answers, all goes ahead."""
    from orca_core import OrcaJointPositions
    hand = _hand_with_map(jmap, tmp_path)
    try:
        hand._compute_wrap_offsets_dict()
        hand._commanded_shares = {}
        flaky = _FlakyReads(hand._motor_client)
        monkeypatch.setattr(hand, "_motor_client", flaky)
        hand._seed_commanded_shares(retry_interval=0.0)
        assert hand._commanded_shares == {}                      # nothing taken from a failed read
        before = np.array(hand.get_motor_pos())
        with pytest.raises(RuntimeError, match="index_abd"):
            hand._set_joint_positions(OrcaJointPositions({"index_mcp": 45.0}))
        np.testing.assert_array_equal(np.array(hand.get_motor_pos()), before)
        hand._set_joint_positions(OrcaJointPositions({"wrist": 5.0}))           # uncoupled: goes
        assert set(hand._commanded_shares) == {"wrist"}
        # Within _SEED_REFUSE_S of the failed read: refused at once, the bus not read again.
        flaky.ok = True
        reads = flaky.reads
        with pytest.raises(RuntimeError, match="not read again"):
            hand._set_joint_positions(OrcaJointPositions({"index_mcp": 45.0}))
        assert flaky.reads == reads
        hand._seed_refuse_until = 0.0                                          # the window passed
        hand._set_joint_positions(OrcaJointPositions({"index_mcp": 45.0}))
        assert set(hand._commanded_shares) == set(jmap.joints)
        assert hand._motor_to_joint_pos(np.array(hand.get_motor_pos()))["index_mcp"] == pytest.approx(45.0, abs=1e-3)
    finally:
        hand.disconnect()


def test_the_loop_does_not_start_against_an_unknown_coupled_joint(jmap, tmp_path, monkeypatch):
    from orca_core.control import JointController, JointLoopThread
    from tests._loop_helpers import StaticEncoderSource, encoder_reading_from_joint_angles, make_calibrated_hand
    config = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", "orcahand-joint-right", "config.yaml")
    copy_model_config(config, tmp_path / "config.yaml")
    hand = make_calibrated_hand(str(tmp_path / "config.yaml"))
    try:
        hand._joint_map = JointMap.from_doc(jmap.doc, hand.config.joint_ids)
        hand._commanded_shares = {}
        joints = [j for j in hand._encoder_backed_joints() if j != "index_abd"]
        encoder = StaticEncoderSource(encoder_reading_from_joint_angles(hand, {j: 0.0 for j in joints}))
        monkeypatch.setattr(hand, "_motor_client", _FlakyReads(hand._motor_client))
        loop = JointLoopThread(hand, encoder, JointController(num_joints=len(joints)), target_hz=100, joints=joints)
        with pytest.raises(RuntimeError, match="needs where index_abd sit"):
            loop.prime_for_step()
    finally:
        hand.disconnect()


def test_an_absent_motor_is_never_taken_as_a_reading(jmap, tmp_path, monkeypatch):
    """A motor that did not answer at connect reads the reader's cache (zero) with last_read_ok
    still True: it is taken at rest, never recorded, and moves no other joint's angle."""
    from orca_core import OrcaJointPositions
    hand = _hand_with_map(jmap, tmp_path)
    try:
        hand._compute_wrap_offsets_dict()
        mid = hand.config.joint_to_motor_map["index_abd"]
        monkeypatch.setattr(type(hand._motor_client), "absent_motor_ids", lambda self: [mid], raising=False)
        assert hand.absent_motor_ids == [mid]
        hand._commanded_shares = {}
        hand._set_joint_positions(OrcaJointPositions({"index_mcp": 45.0}))
        assert "index_abd" not in hand._commanded_shares
        assert set(hand._commanded_shares) == set(jmap.joints) - {"index_abd"}
        hand._note_motor_targets({mid: 0.0})
        assert "index_abd" not in hand._commanded_shares
        # Reading: the absent slot moves no other joint (index_abd taken at rest).
        motors = np.array(hand.get_motor_pos(), dtype=float)
        a = hand._motor_to_joint_pos(motors)
        motors[hand.config.motor_id_to_idx_dict[mid]] += 0.3
        b = hand._motor_to_joint_pos(motors)
        assert all(a[j] == pytest.approx(b[j], abs=1e-12) for j in jmap.joints if j != "index_abd")
        held = {j: v for j, v in hand._commanded_shares.items()}
        assert jmap.angles_of(held)["index_mcp"] == pytest.approx(45.0, abs=1e-3)
    finally:
        hand.disconnect()


def test_over_travel_waits_for_the_motor_modes(jmap, tmp_path):
    """Fingers over-travel only once their motors were put in current_based_position with the
    goal current set this connect, re-read every cycle (the loop may start before init_joints)."""
    hand, loop, plant, step, encoder = _loop_with_map(jmap, tmp_path, with_encoder=True, capped=False)
    try:
        names = loop.joint_names
        i = names.index("index_pip")
        assert loop._map_overtravel_now()[i] == 0.0
        hand.set_control_mode("current_based_position")
        assert loop._map_overtravel_now()[i] == 0.0              # goal current not set yet
        hand.set_max_current(300)
        hand._ensure_motor_modes()
        assert loop._map_overtravel_now()[i] == np.inf
        hand.set_control_mode("position")
        assert loop._map_overtravel_now()[i] == 0.0
        w = names.index("wrist")
        assert 0.0 < loop._map_overtravel_now()[w] < 0.1
    finally:
        hand.disconnect()


def test_an_uncalibrated_motor_does_not_cost_a_read_per_command(jmap, tmp_path):
    from orca_core import OrcaJointPositions
    hand = _hand_with_map(jmap, tmp_path)
    try:
        mid = hand.config.joint_to_motor_map["pinky_abd"]
        limits = dict(hand.calibration.motor_limits_dict)
        limits[mid] = [None, None]
        hand._calibration = dc.replace(hand.calibration, motor_limits_dict=limits)
        hand._compute_wrap_offsets_dict()
        hand._commanded_shares = {}
        calls = {"n": 0}
        real = hand.get_motor_pos

        def counted(*a, **k):
            calls["n"] += 1
            return real(*a, **k)
        hand.get_motor_pos = counted
        for v in range(20):
            hand._set_joint_positions(OrcaJointPositions({"index_mcp": 20.0 + v}))
        assert calls["n"] == 1
    finally:
        hand.disconnect()


# --- review 5: motor modes as the bus reports them, refused commands change nothing ------------


def test_capping_follows_the_modes_the_motors_report(jmap, tmp_path):
    """Read from the bus at connect and after each change: a motor left in current-based
    position by calibration counts once a goal current is set, even when nothing in this
    session set its mode (the console); a motor that skipped a mode change keeps what it holds."""
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        assert hand._current_capped_joints() == set()            # mock powers up in position mode
        for m in hand.config.motor_ids:
            client._operating_mode[m] = 5                         # left so in EEPROM
        hand._read_motor_modes()                                  # as connect reads them
        assert hand._current_capped_joints() == set()            # goal current at its limit: no cap
        hand.set_max_current(300)                                 # what the console does
        assert hand._modes_stale                                  # within 0.5 s of the last read
        hand._ensure_motor_modes()                                # as the loop's start does
        capped = hand._current_capped_joints()
        assert "index_pip" in capped and "wrist" in capped
        skipped = hand.config.joint_to_motor_map["index_pip"]
        real = client.set_operating_mode

        def skipping(ids, mode):                                  # did not ack the torque-off
            real([m for m in ids if m != skipped], mode)
        client.set_operating_mode = skipping
        hand.set_control_mode("position")
        capped = hand._current_capped_joints()
        assert capped == {"index_pip"}                            # still in mode 5, as read back
    finally:
        hand.disconnect()


def test_an_unreadable_mode_leaves_the_fingers_within_travel_and_says_so(jmap, tmp_path, caplog):
    import logging
    hand, loop, plant, step, encoder = _loop_with_map(jmap, tmp_path, with_encoder=True)
    try:
        def broken(*a, **k):
            raise OSError("no status packet")
        hand._motor_client.read_config_register = broken
        hand._read_motor_modes()
        assert hand._current_capped_joints() == set()
        with caplog.at_level(logging.INFO, logger="orca_core.control.joint_loop"):
            loop.prime_for_step()
        assert any("held within their calibrated travel" in r.message and "could not be read" in r.message
                   for r in caplog.records)
        assert loop._map_overtravel_now()[loop.joint_names.index("index_pip")] == 0.0
    finally:
        hand.disconnect()


def test_an_absent_joint_reads_none_is_held_at_rest_and_flags_its_partners(jmap, tmp_path, monkeypatch):
    from orca_core import OrcaJointPositions
    hand = _hand_with_map(jmap, tmp_path)
    try:
        hand._compute_wrap_offsets_dict()
        mid = hand.config.joint_to_motor_map["wrist"]
        monkeypatch.setattr(type(hand._motor_client), "absent_motor_ids", lambda self: [mid], raising=False)
        reading = hand._motor_to_joint_pos(np.array(hand.get_motor_pos(), dtype=float))
        assert reading["wrist"] is None
        approx = hand.map_approximate_joints
        assert approx["index_pip"] == ["wrist"] and "wrist" not in approx
        assert hand.joint_ranges_info["map_approximate"] == approx
        # Naming the absent wrist changes nothing for the others: it is held at rest either way.
        a = hand._joint_to_motor_pos({"index_pip": 40.0, "wrist": -20.0})
        b = hand._joint_to_motor_pos({"index_pip": 40.0, "wrist": 20.0})
        i = hand.config.motor_id_to_idx_dict[hand.config.joint_to_motor_map["index_pip"]]
        assert a[i] == pytest.approx(b[i], abs=1e-12)
    finally:
        hand.disconnect()


def test_a_refused_mixed_command_leaves_the_loop_target_alone(tmp_path, monkeypatch):
    """A command naming a loop joint and an open-loop joint: when the open-loop part is refused
    (here: raises), the loop joint's target has not been taken either."""
    from orca_core import OrcaJointPositions
    from orca_core.hardware_hand import OrcaHand
    from tests._hand_feedback_helpers import make_calibrated_joint_feedback_hand
    config = os.path.join(os.path.dirname(orca_core.__file__), "models", "v2", "orcahand-joint-right", "config.yaml")
    folder = tmp_path / "orcahand-joint-right"
    folder.mkdir()
    copy_model_config(config, folder / "config.yaml")
    hand = make_calibrated_joint_feedback_hand(str(folder / "config.yaml"))
    enc = {j: v for j, v in hand.calibration.joint_encoder_calibration_dict.items() if not j.startswith("thumb")}
    hand.calibration = dc.replace(hand.calibration, joint_encoder_calibration_dict=enc)
    ok, msg = hand.connect()
    assert ok, msg
    try:
        loop = hand._loop
        i = loop.joint_names.index("index_mcp")
        before = float(loop._target_deg[i])

        def refuse(self, joint_pos):
            raise RuntimeError("refused")
        monkeypatch.setattr(OrcaHand, "_set_joint_positions", refuse)
        with pytest.raises(RuntimeError):
            hand._set_joint_positions(OrcaJointPositions({"index_mcp": before - 20.0, "thumb_mcp": 10.0}))
        assert float(loop._target_deg[i]) == before
    finally:
        hand.disconnect()


def test_a_goal_current_at_the_motors_own_limit_is_no_cap(jmap, tmp_path):
    """Motors in current-based position holding their power-up goal current (= their own
    limit): not capped, so no over-travel (the console before it writes a ceiling)."""
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        for m in hand.config.motor_ids:
            client._operating_mode[m] = 5
        hand._read_motor_modes()
        assert hand._current_capped_joints() == set()
        assert all(v == client.max_current_ma for v in hand._goal_currents.values())
        client.write_desired_current(list(hand.config.motor_ids), np.full(len(hand.config.motor_ids), 0.85 * client.max_current_ma))
        hand._read_motor_modes()
        assert hand._current_capped_joints() == set()            # 85 % of the limit: not clearly below
        client.write_desired_current(list(hand.config.motor_ids), np.full(len(hand.config.motor_ids), 300.0))
        hand._read_motor_modes()
        assert "index_pip" in hand._current_capped_joints()
    finally:
        hand.disconnect()


def test_a_ceiling_stepped_quickly_is_read_back_once_lazily(jmap, tmp_path):
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        calls = {"n": 0}
        real = client.read_goal_currents

        def counted(*a, **k):
            calls["n"] += 1
            return real(*a, **k)
        client.read_goal_currents = counted
        hand._modes_read_at = time.monotonic()
        for c in range(20):                       # a routine stepping the ceiling
            hand.set_max_current(100 + c)
        assert calls["n"] == 0 and hand._modes_stale
        assert hand._current_capped_joints() == set()            # stale: none, read in the background
    finally:
        hand.disconnect()


def test_without_a_map_the_modes_are_never_read(tmp_path):
    folder = tmp_path / "orcahand-right"
    folder.mkdir()
    copy_model_config(MODEL, folder / "config.yaml")
    hand = MockOrcaHand(config_path=str(folder / "config.yaml"))
    assert hand.connect()[0]
    try:
        assert hand.joint_map is None
        client = hand._motor_client
        seen = []
        for name in ("read_config_register", "read_goal_currents", "read_motor_current_limits"):
            real = getattr(client, name)
            setattr(client, name, (lambda real, name: lambda *a, **k: (seen.append(name), real(*a, **k))[1])(real, name))
        hand.set_max_current(300)
        hand.set_control_mode("current_based_position")
        assert seen == []
    finally:
        hand.disconnect()


def test_an_absent_map_joints_motor_is_not_written(jmap, tmp_path, monkeypatch):
    from orca_core import OrcaJointPositions
    hand = _hand_with_map(jmap, tmp_path)
    try:
        mid = hand.config.joint_to_motor_map["index_pip"]
        monkeypatch.setattr(type(hand._motor_client), "absent_motor_ids", lambda self: [mid], raising=False)
        motors = hand._joint_to_motor_pos({"index_pip": 60.0, "index_mcp": 30.0})
        assert motors[hand.config.motor_id_to_idx_dict[mid]] is None
        assert motors[hand.config.motor_id_to_idx_dict[hand.config.joint_to_motor_map["index_mcp"]]] is not None
    finally:
        hand.disconnect()


def test_the_stall_bound_and_an_abort_mid_read(jmap, tmp_path):
    """A goal current above the family's stall-based bound is no cap even far below the limit;
    an abort stops a read between round trips and leaves the record stale."""
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        for m in hand.config.motor_ids:
            client._operating_mode[m] = 5
        client.write_desired_current(list(hand.config.motor_ids), np.full(len(hand.config.motor_ids), 300.0))
        hand._read_motor_modes()
        assert "index_pip" in hand._current_capped_joints()
        type(client).capped_goal_current_max_ma = 200.0
        try:
            assert hand._current_capped_joints() == set()
        finally:
            del type(client).capped_goal_current_max_ma
        real = client.read_goal_currents
        n = {"calls": 0}

        def aborting(ids):
            n["calls"] += 1
            if n["calls"] == 3:
                hand._abort_mode_reads()          # e.g. a torque-off mid-read
            return real(ids)
        client.read_goal_currents = aborting
        hand._read_motor_modes()
        assert n["calls"] == 3 and hand._modes_stale
        assert "interrupted" in hand._mode_read_problem
    finally:
        hand.disconnect()


def test_a_read_spanning_a_ceiling_write_is_not_kept_as_fresh(jmap, tmp_path):
    """A mode read in flight while set_max_current writes would save the goal currents from
    before the write: the write stops it, so the record stays stale until read again."""
    import threading
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        for m in hand.config.motor_ids:
            client._operating_mode[m] = 5
        client.write_desired_current(list(hand.config.motor_ids), np.full(len(hand.config.motor_ids), 300.0))
        real = client.read_goal_currents
        started, go = threading.Event(), threading.Event()

        def slow(ids):
            out = real(ids)
            started.set()
            go.wait(0.3)
            return out
        client.read_goal_currents = slow
        reader = threading.Thread(target=hand._read_motor_modes)
        reader.start()
        started.wait(2.0)
        client.read_goal_currents = real
        hand._modes_read_at = time.monotonic()           # within 0.5 s: the write marks stale only
        hand.set_max_current(client.max_current_ma)      # uncapped from here on
        go.set()
        reader.join(2.0)
        # Either stale, or read again after the write: never the 300 mA from before it.
        assert hand._modes_stale or all(v == client.max_current_ma for v in hand._goal_currents.values())
        assert hand._current_capped_joints() == set()
    finally:
        hand.disconnect()


def test_a_read_started_before_the_ceiling_write_takes_the_lock_is_not_kept_as_fresh(jmap, tmp_path):
    """Review 4 Dec: a read started after set_max_current's abort but before its write (the record stale)
    read a goal current from before the write, finished after the write's own read and was kept as fresh."""
    import threading
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        for m in hand.config.motor_ids:
            client._operating_mode[m] = 5
        client.write_desired_current(list(hand.config.motor_ids), np.full(len(hand.config.motor_ids), 300.0))
        hand._read_motor_modes()
        read_one, go = threading.Event(), threading.Event()
        real_goal, real_connected, real_abort = client.read_goal_currents, hand.is_connected, hand._abort_mode_reads

        def goal(ids):
            out = real_goal(ids)
            if threading.current_thread() is reader:
                read_one.set()                           # one goal current read from before the write
            return out

        def connected():
            if threading.current_thread() is reader and read_one.is_set():
                go.wait(2.0)                             # between round trips, outside the motor lock
            return real_connected()

        def abort():
            real_abort()
            if not reader.is_alive() and not read_one.is_set():
                reader.start()                           # after set_max_current's first abort
                read_one.wait(2.0)
        client.read_goal_currents, hand.is_connected, hand._abort_mode_reads = goal, connected, abort
        reader = threading.Thread(target=hand._read_motor_modes)
        hand._modes_read_at = float("-inf")              # the write reads back at once
        hand.set_max_current(client.max_current_ma)
        hand._abort_mode_reads = real_abort
        go.set()
        reader.join(2.0)
        assert hand._modes_stale or all(v == client.max_current_ma for v in hand._goal_currents.values())
    finally:
        hand.disconnect()


@pytest.mark.parametrize("kind", ["hold_off", "release"])
def test_a_read_started_during_a_fault_action_is_not_kept_as_fresh(jmap, tmp_path, kind):
    """Review 4 Dec: a hold's or a release's abort came before its write, so a read the joint loop started in
    between could finish with the goal current from before the write and be kept as fresh (a released finger
    still capped). The write now stops such a read too, and the record is stale until read again."""
    from orca_core.hardware.motor_faults import HOLD_OFF, RELEASE, FaultAction
    hand = _hand_with_map(jmap, tmp_path)
    try:
        client = hand._motor_client
        motor = hand.config.joint_to_motor_map["index_pip"]
        before, after = (client.max_current_ma, 0.0) if kind == "hold_off" else (0.0, client.max_current_ma)
        client._goal_cur[motor] = before

        def write(motor_id):
            hand._read_motor_modes()                     # the joint loop's read, done just before the write lands
            client._goal_cur[int(motor_id)] = after
            return True
        setattr(client, "hold_motor_off" if kind == "hold_off" else "release_motor", write)
        hand._run_fault_actions([FaultAction(HOLD_OFF if kind == "hold_off" else RELEASE, motor, "test")], client)
        assert hand._modes_stale, "read again before the joint loop trusts it"
        hand._ensure_motor_modes()
        assert hand._goal_currents[motor] == after
    finally:
        hand.disconnect()
