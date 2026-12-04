"""What a re-measure after a failed check starts from (hand_study.start_from): the hand's last good map,
else the model's ranges, put in force after the file it replaces is archived."""
import json
import shutil

import pytest
import yaml

from hand_study import paths, run_hand, start_from
from test_check_verdict import check


HAND = "ser-0001"
MODEL = "orcahand-right"


@pytest.fixture
def home(tmp_path, monkeypatch):
    """ORCA_HOME with the hand's folder; its rig runs in tmp_path/runs (run_hand.runs_dir)."""
    monkeypatch.setenv("ORCA_HOME", str(tmp_path / "orca"))
    from orca_core import hand_store
    folder = hand_store.hand_dir(HAND)
    folder.mkdir(parents=True)
    hand_store.write_doc(folder / hand_store.HAND_FILE, {"id": HAND, "model": MODEL})
    runs = tmp_path / "runs" / HAND
    runs.mkdir(parents=True)
    monkeypatch.setattr(run_hand, "runs_dir", lambda hand_id, rig_id=None: runs)
    monkeypatch.setattr(run_hand, "outcome", lambda run: {"successful": paths.run_info(run).get("successful") is True})
    return folder, runs


def measurement(runs, name, lo=-20.0, ok=True, parent=None, start=None):
    """A measurement run; `parent`: the run whose ranges were in force when it was measured (its
    calibration archive's joint_ranges.yaml, night.calibrate), "model" the model's ranges (its archive's
    hand_map.yaml says so), None no archive (it cannot be told); `start`: its run.yaml's start_from."""
    f = runs / name
    (f / "proposed").mkdir(parents=True)
    (f / "run.yaml").write_text(yaml.safe_dump({"hand": HAND, "protocol": run_hand.MEASURE, "started": name,
                                                "successful": ok, **({"start_from": start} if start else {})}))
    (f / "proposed" / "joint_ranges.yaml").write_text(yaml.safe_dump(
        {"schema": 1, "measured_at": "2026-12-04T03:30:17Z", "source": f"camera rig r, run {name}",
         "joint_roms": {"index_abd": [lo, 28.0], "wrist": [-50.0, 40.0]}}))
    calib = f / f"calib_q{name}"
    if parent == "model":
        calib.mkdir()
        (calib / "hand_map.yaml").write_text(yaml.safe_dump({"joint_ranges": "model", "joints": {}}))
    elif parent:
        calib.mkdir()
        (calib / "joint_ranges.yaml").write_text(yaml.safe_dump(
            {"schema": 1, "source": f"camera rig r, run {parent}, sessions s-{parent}-N06-hybrid, calibration q{parent}",
             "joint_roms": {"index_abd": [-21.0, 28.0]}}))
    return f


def camera_check(runs, name, of, steer=2.4, ended=True, differs=(), **over):
    f = runs / name
    (f / "proposed").mkdir(parents=True)
    info = {"hand": HAND, "protocol": run_hand.CHECK, "check_of": str(of), "started": name}
    if ended:
        info["successful"] = True
    (f / "run.yaml").write_text(yaml.safe_dump(info))
    doc = {**check(steer=steer, **over), "differs": list(differs), "of": str(of)}
    (f / "proposed" / "check.json").write_text(json.dumps(doc))
    return f


def test_a_re_measure_starts_from_the_newest_map_whose_newest_check_passes_today(home):
    _, runs = home
    m1 = measurement(runs, "20261203-195523", parent="model")
    camera_check(runs, "20261203-202620", m1)
    m2 = measurement(runs, "20261204-033017", parent="20261202-185115")       # measured from a map of another rig
    camera_check(runs, "20261204-035658", m2)
    camera_check(runs, "20261204-040000", m2, thumb_dip=4.0)        # a later check of it failed for its map
    m3 = measurement(runs, "20261204-060907", parent="model")
    camera_check(runs, "20261204-063603", m3, thumb_dip=4.0)        # passed its old margin, fails today's
    m4 = measurement(runs, "20261204-071941", parent=m3.name)
    camera_check(runs, "20261204-074331", m4, ended=False)          # still running
    camera_check(runs, "20261204-080510", m4, differs=["wrist"])    # other ranges in force: says nothing of it
    assert start_from.failed_in_a_row(HAND) == 1                   # m3's: not a re-measure, so it stops there
    camera_check(runs, "20261204-064000", m3, thumb_dip=4.0)        # m3 checked again: still one map
    assert start_from.failed_in_a_row(HAND) == 1
    info = yaml.safe_load((m3 / "run.yaml").read_text())
    (m3 / "run.yaml").write_text(yaml.safe_dump({**info, "start_from": {"kind": "defaults", "run": None, "failed": str(m2)}}))
    assert start_from.failed_in_a_row(HAND) == 2                   # m3 re-measured m2, whose newest check failed too
    m5 = measurement(runs, "20261204-090000", ok=False, parent="model")
    camera_check(runs, "20261204-093000", m5)                       # its measurement did not succeed
    got = start_from.last_good_map(HAND)
    assert got["kind"] == start_from.GOOD and got["run"] == str(m1) and got["check"].endswith("20261203-202620")
    assert start_from.last_good_map(HAND, exclude=m1) is None
    c = start_from.choose(HAND, failed=m3)
    assert c["kind"] == start_from.GOOD and "20261203-195523" in c["why"] and c["chosen_by"] == "rule"
    assert c["parent"] is None and c["lineage"] == []              # m3 was measured from the model's ranges
    assert [(e["run"], e["why"].split(" (")[0]) for e in c["excluded"]] == [
        ("20261204-060907", "its check just failed"), ("20261202-185115", "in the lineage of 20261204-033017"),
        ("20261204-090000", "its measurement did not succeed"), ("20261204-033017", "its newest check fails today's rules")]
    assert start_from.choose(HAND, failed=m1)["kind"] == start_from.DEFAULTS


def test_never_a_map_in_the_lineage_of_a_failed_map_p7_inherited_p6_s_thumb_dip_stop(home):
    """hand-D, 4 Dec: P7 (060907) was measured with P6 (052944) in force and inherited its bad thumb_dip
    stop; P6's own check passed, and P6 was measured from P5. After P7's check fails, neither P6 nor P5
    is a start (P7's lineage), only a good map of another line (G, measured from the model's ranges);
    the operator may still choose the model's ranges. The lineage comes from the calibration archives,
    or from the start_from a re-measure records."""
    _, runs = home
    g = measurement(runs, "20261204-030000", parent="model")
    camera_check(runs, "20261204-033000", g)
    p5 = measurement(runs, "20261204-044848", parent="model")
    camera_check(runs, "20261204-051747", p5)
    p6 = measurement(runs, "20261204-052944", parent="20261204-044848")
    camera_check(runs, "20261204-055711", p6, steer=2.63)
    p7 = measurement(runs, "20261204-060907", parent="20261204-052944")
    camera_check(runs, "20261204-063603", p7, steer=2.56, thumb_dip=4.96)
    assert start_from.parent_info(p7) == (p6.name, "archive") and start_from.parent_info(p5) == (None, start_from.ROOT)
    assert start_from.lineage(HAND, None, p7) == ([p6.name, p5.name], None)
    c = start_from.choose(HAND, failed=str(p7))
    assert c["kind"] == start_from.GOOD and c["run"] == str(g) and c["parent"] == p6.name and c["lineage"] == [p6.name, p5.name]
    assert [e["run"] for e in c["excluded"]] == [p7.name, p6.name, p5.name]
    assert c["excluded"][1]["why"].startswith(f"in the lineage of {p7.name} (its parent), whose check just failed")
    assert c["excluded"][2]["why"].startswith(f"in the lineage of {p7.name} (2 maps back)")
    model = start_from.choose(HAND, failed=str(p7), model_ranges=True)
    assert model["kind"] == start_from.DEFAULTS and model["chosen_by"] == "operator" and model["run"] is None
    assert model["excluded"][-1] == {"run": g.name, "why": "the operator chose the model's ranges"}
    # P8 re-measured P7 from G (start_from) and failed too: G is P8's lineage, P6 and P5 stay out as P7's,
    # so the model's ranges, the root
    p8 = measurement(runs, "20261204-064627", parent=g.name, start={"kind": start_from.GOOD, "run": str(g), "failed": str(p7)})
    camera_check(runs, "20261204-070915", p8, thumb_dip=4.5)
    assert start_from.parent_info(p8) == (g.name, "start_from")
    again = start_from.choose(HAND, failed=p8)
    assert again["kind"] == start_from.DEFAULTS and [e["run"] for e in again["excluded"]] == [p8.name, g.name, p6.name, p5.name, p7.name]
    assert again["excluded"][2]["why"].startswith(f"in the lineage of {p7.name} (its parent), whose check failed for its map")
    assert "the root" in again["why"] and start_from.failed_in_a_row(HAND) == 2
    # a re-measure from the model's ranges is a root, whatever its archive's file says
    p9 = measurement(runs, "20261204-071941", parent="20261204-064627", start={"kind": start_from.DEFAULTS, "run": None})
    assert start_from.parent_info(p9) == (None, start_from.ROOT)
    assert start_from.parent_info(runs / "20261204-000000") == (None, start_from.UNKNOWN)
    # the archive's file names its run only as hardstops.measured_by writes it, and only when its ranges
    # were those in force (its hand_map.yaml): else the board's were, and the parent cannot be told
    calib = p7 / f"calib_q{p7.name}"
    (calib / "hand_map.yaml").write_text(yaml.safe_dump({"joint_ranges": "measured", "joints": {"index_abd": {"motor": 3, "rom": [-21.0, 28.0]}}}))
    assert start_from.parent_of(p7) == p6.name
    (calib / "hand_map.yaml").write_text(yaml.safe_dump({"joint_ranges": "measured", "joints": {"index_abd": {"motor": 3, "rom": [-25.0, 28.0]}}}))
    assert start_from.parent_info(p7) == (None, start_from.UNKNOWN)
    (calib / "hand_map.yaml").unlink()
    doc = yaml.safe_load((calib / "joint_ranges.yaml").read_text())
    (calib / "joint_ranges.yaml").write_text(yaml.safe_dump({**doc, "source": f"overnight candidate -- was: {doc['source']}"}))
    assert start_from.parent_info(p7) == (None, start_from.UNKNOWN)
    (calib / "joint_ranges.yaml").write_text(yaml.safe_dump({**doc, "source": "model ranges (orcahand-right), put in force"}))
    assert start_from.parent_info(p7) == (None, start_from.ROOT)


def test_never_a_map_measured_from_a_failed_map_p8_and_p9_after_p7(home):
    """Diego, 4 Dec: a map measured from a failed map, directly or through others,
    has its knots: P8 (measured from P7) and P9 (from P8) passed their checks, yet after P7 fails neither
    is a start; nor are they after a later failure elsewhere. A map of another line still is."""
    _, runs = home
    g = measurement(runs, "20261204-030000", parent="model")
    camera_check(runs, "20261204-033000", g)
    p6 = measurement(runs, "20261204-052944", parent="model")
    camera_check(runs, "20261204-055711", p6)
    p7 = measurement(runs, "20261204-060907", parent=p6.name)
    camera_check(runs, "20261204-063603", p7, thumb_dip=4.96)
    p8 = measurement(runs, "20261204-064627", parent=p7.name)
    camera_check(runs, "20261204-070915", p8)
    p9 = measurement(runs, "20261204-071941", parent=p8.name)
    camera_check(runs, "20261204-074331", p9)
    c = start_from.choose(HAND, failed=p7)
    assert c["kind"] == start_from.GOOD and c["run"] == str(g)
    why = {e["run"]: e["why"] for e in c["excluded"]}
    assert list(why) == [p7.name, p6.name, p9.name, p8.name]
    assert why[p8.name].startswith(f"measured from {p7.name} (directly), whose check just failed")
    assert why[p9.name].startswith(f"measured from {p7.name} (2 maps down), whose check just failed")
    # another map fails later (a re-measure from G): P8 and P9 stay out as P7's descendants
    q = measurement(runs, "20261204-080000", parent=g.name, start={"kind": start_from.GOOD, "run": str(g), "failed": str(p7)})
    camera_check(runs, "20261204-083000", q, thumb_dip=4.5)
    again = start_from.choose(HAND, failed=q)
    assert again["kind"] == start_from.DEFAULTS
    why = {e["run"]: e["why"] for e in again["excluded"]}
    assert why[p9.name].endswith("whose check failed for its map: it inherited its faults")
    assert why[p7.name].startswith("its newest check fails today's rules")       # a failed map: its own reason


def test_a_map_whose_parent_cannot_be_told_is_taken_as_measured_from_the_stand_in(home):
    """G was measured after P7 with no calibration archive: the newest successful measurement before it
    (P7, failed) stands in for its parent, so G is out, and its record says the link is a stand-in."""
    _, runs = home
    a = measurement(runs, "20261204-030000", parent="model")
    camera_check(runs, "20261204-033000", a)
    p7 = measurement(runs, "20261204-060907", parent="model")
    camera_check(runs, "20261204-063603", p7, thumb_dip=4.96)
    g = measurement(runs, "20261204-070000")                         # no archive
    camera_check(runs, "20261204-073000", g)
    c = start_from.choose(HAND, failed=p7)
    assert c["kind"] == start_from.GOOD and c["run"] == str(a)
    why = {e["run"]: e["why"] for e in c["excluded"]}
    assert why[g.name] == (f"taken as measured from {p7.name} (directly), whose check just failed: the parent of "
                           f"{g.name} cannot be told, the newest successful measurement before it stands in")


def test_where_a_lineage_cannot_be_told_the_newest_successful_measurement_before_it_stands_in(home):
    """Diego, 4 Dec: a failed map whose parent cannot be told (no calibration archive of its own): the
    newest successful measurement before it stands in for its parent, and its lineage is followed on;
    so for an ancestor whose own parent cannot be told."""
    _, runs = home
    a = measurement(runs, "20261204-030000", parent="model")
    camera_check(runs, "20261204-033000", a)
    z = measurement(runs, "20261204-035000", parent="model")
    camera_check(runs, "20261204-038000", z)
    b = measurement(runs, "20261204-040000", parent=z.name)
    camera_check(runs, "20261204-043000", b)
    measurement(runs, "20261204-045000", ok=False)                   # not successful: no stand-in
    x = measurement(runs, "20261204-050000")                         # no archive
    camera_check(runs, "20261204-053000", x, thumb_dip=4.0)
    c = start_from.choose(HAND, failed=x)
    assert c["kind"] == start_from.GOOD and c["run"] == str(a) and c["parent"] is None and c["lineage"] == [b.name, z.name]
    assert [e["run"] for e in c["excluded"]] == [x.name, b.name, z.name]
    assert c["excluded"][1]["why"].startswith(f"in the lineage of {x.name} (its parent), whose check just failed: "
                                              f"the newest successful measurement before {x.name}")
    assert c["excluded"][2]["why"].startswith(f"in the lineage of {x.name} (2 maps back)")
    # an ancestor that cannot be told: the one before it
    y = measurement(runs, "20261204-060000", parent=x.name, start={"kind": start_from.GOOD, "run": str(x)})
    camera_check(runs, "20261204-063000", y, thumb_dip=4.0)
    assert start_from.lineage(HAND, None, y) == ([x.name], x.name)
    assert start_from.traced(HAND, None, y) == [(x.name, None), (b.name, x.name), (z.name, None)]


def test_an_archive_that_cannot_be_read_or_names_its_own_run_tells_nothing(home):
    """parent_info reads only the run's own archive (calib_q<run>), never raises, and a source that
    names the run itself cannot be its parent."""
    _, runs = home
    m = measurement(runs, "20261204-060000", parent="20261204-050000")
    calib = m / f"calib_q{m.name}"
    assert start_from.parent_info(m) == ("20261204-050000", "archive")
    (calib / "hand_map.yaml").write_text(yaml.safe_dump({"joints": {"index_abd": {"rom": "wide"}}}))
    assert start_from.parent_info(m) == (None, start_from.UNKNOWN)
    (calib / "hand_map.yaml").unlink()
    (calib / "joint_ranges.yaml").write_text(yaml.safe_dump({"source": "camera rig r, run 20261204-050000", "joint_roms": [1, 2]}))
    (calib / "hand_map.yaml").write_text(yaml.safe_dump({"joints": {"index_abd": {"rom": [1.0, 2.0]}}}))
    assert start_from.parent_info(m) == (None, start_from.UNKNOWN)
    (calib / "hand_map.yaml").unlink()
    (calib / "joint_ranges.yaml").write_text(yaml.safe_dump({"source": f"camera rig r, run {m.name}", "joint_roms": {}}))
    assert start_from.parent_info(m) == (None, start_from.UNKNOWN)
    other = m / "calib_q20261204-070000"                             # an archive of a later run: not its own
    other.mkdir()
    (other / "joint_ranges.yaml").write_text(yaml.safe_dump({"source": "camera rig r, run 20261204-050000", "joint_roms": {}}))
    calib_file = calib / "joint_ranges.yaml"
    calib_file.unlink()
    assert start_from.parent_info(m) == (None, start_from.UNKNOWN)


@pytest.mark.parametrize("over", [{"short": 3.8}, {"steer": 5.2}])
def test_a_commanded_or_motor_error_too_high_never_counts_as_a_failed_map(home, over):
    """Diego, 4 Dec: the motor error over 3.5 deg or the commanded error over 4.9 deg sets the hand
    aside: no map failure in the count, and it ends the count like a pass; with a joint over its limit
    too, the map counts. Such a map is no good start either."""
    _, runs = home
    m1 = measurement(runs, "20261204-033017", parent="model")
    camera_check(runs, "20261204-035658", m1, thumb_dip=4.0)                 # the map failed
    m2 = measurement(runs, "20261204-040924", start={"kind": start_from.DEFAULTS, "run": None, "failed": str(m1)})
    camera_check(runs, "20261204-043651", m2, **over)                        # set aside, not the map
    assert start_from.failed_in_a_row(HAND) == 0
    assert start_from.last_good_map(HAND) is None
    camera_check(runs, "20261204-044000", m2, thumb_dip=4.0, **over)         # both: the map counts
    assert start_from.failed_in_a_row(HAND) == 2
    camera_check(runs, "20261204-045000", m2, n=8, thumb_dip=4.0)            # too few poses: the photos, not the map
    assert start_from.failed_in_a_row(HAND) == 0


def test_the_last_good_map_is_put_in_force_after_the_file_it_replaces_is_archived(home):
    from orca_core import hand_store, hand_units
    folder, runs = home
    good = measurement(runs, "20261203-195523", lo=-12.5)
    camera_check(runs, "20261203-202620", good)
    failed = measurement(runs, "20261204-060907", lo=-30.0, parent="model")
    shutil.copy(failed / "proposed" / "joint_ranges.yaml", folder / "joint_ranges.yaml")   # the failed map in force
    rec = start_from.put_in_force(HAND, start_from.choose(HAND, failed=failed), MODEL, failed=str(failed))
    doc = hand_store.read_doc(folder / "joint_ranges.yaml", "joint_ranges")
    assert doc["joint_roms"]["index_abd"] == [-12.5, 28.0] and doc["source"].endswith("run 20261203-195523")
    assert doc["chosen"]["how"] == hand_units.HOW_RESTORED and doc["chosen"]["at"] == rec["at"]
    kept = hand_store.read_doc(rec["archived"], "archive")["record"]
    assert kept["file"]["joint_roms"]["index_abd"] == [-30.0, 28.0] and kept["failed"] == str(failed)
    assert kept["replaced_by"]["kind"] == start_from.GOOD and rec["ranges"] == ["index_abd", "wrist"]
    assert start_from.in_force(HAND, MODEL, rec) is None
    hand_store.write_doc(folder / "joint_ranges.yaml", {**doc, "joint_roms": {"index_abd": [-1.0, 2.0]}})
    assert "not the one put in force" in start_from.in_force(HAND, MODEL, rec)
    # the run records it
    assert json.loads(json.dumps(rec)) == rec
    assert start_from.from_env() is None


def test_without_a_good_map_the_model_s_ranges_are_put_in_force_never_the_failed_map(home, monkeypatch):
    from hand_study.mapping import orca_core_config
    from orca_core import hand_store
    folder, runs = home
    failed = measurement(runs, "20261204-060907", lo=-30.0)
    camera_check(runs, "20261204-063603", failed, thumb_dip=4.0)
    shutil.copy(failed / "proposed" / "joint_ranges.yaml", folder / "joint_ranges.yaml")
    start = start_from.choose(HAND, failed=failed)
    assert start["kind"] == start_from.DEFAULTS
    rec = start_from.put_in_force(HAND, start, MODEL)
    doc = hand_store.read_doc(folder / "joint_ranges.yaml", "joint_ranges")
    model = orca_core_config(MODEL).joint_roms_dict
    assert doc["joint_roms"] == {j: [float(r[0]), float(r[1])] for j, r in model.items()} and "joint_map" not in doc
    assert doc["source"].startswith(f"model ranges ({MODEL})") and not rec["map"]
    assert start_from.in_force(HAND, MODEL, rec) is None
    monkeypatch.setenv(start_from.START_FROM_ENV, json.dumps(rec))
    assert start_from.from_env() == rec
