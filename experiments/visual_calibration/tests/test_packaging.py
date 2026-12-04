"""The rig code as an installed orca_core ships it (pyproject.toml's wheel: visual_calibration and
hand_study beside orca_core): the hand model it carries, the tracked rigs inside the package, and
the doctor's view of an install, where no checkout sits around it."""
import re
import shutil
from pathlib import Path

import pytest
import yaml

from visual_calibration import doctor, hand_model, rig_config
from visual_calibration.hand_model import BUNDLED, DESCRIPTION_ENV, HandModel, description_root
from visual_calibration.rig_config import RigConfig


def test_the_shipped_hand_model_is_the_default_and_whole(monkeypatch):
    monkeypatch.delenv(DESCRIPTION_ENV, raising=False)
    assert description_root() == BUNDLED
    source = yaml.safe_load((BUNDLED / "SOURCE.yaml").read_text())
    assert re.fullmatch(r"[0-9a-f]{40}", source["commit"]) and hand_model.bundled_commit() == source["commit"]
    have = sorted(str(f.relative_to(BUNDLED)) for f in BUNDLED.rglob("*") if f.is_file() and f.name != "SOURCE.yaml")
    assert have == source["files"]                       # what SOURCE.yaml lists, nothing else
    for side in ("left", "right"):
        model = HandModel.load(side)
        assert model.parts and all(v.path.is_file() for vs in model.parts.values() for v in vs)
        assert str(model.urdf).startswith(str(BUNDLED))


def test_no_file_of_the_shipped_hand_model_is_git_ignored():
    """The wheel leaves out what .gitignore names (its `urdf/` once dropped both URDFs from it)."""
    import shutil
    import subprocess
    if not shutil.which("git") or not (Path(rig_config.__file__).resolve().parents[3] / ".git").exists():
        pytest.skip("not a git checkout")
    files = [str(BUNDLED / f) for f in yaml.safe_load((BUNDLED / "SOURCE.yaml").read_text())["files"]]
    r = subprocess.run(["git", "-C", str(BUNDLED), "check-ignore", "--no-index", *files], capture_output=True, text=True)
    assert r.returncode == 1 and not r.stdout, f"git-ignored, so not in the wheel: {r.stdout}"


def test_a_description_checkout_named_is_the_only_place_looked(tmp_path, monkeypatch):
    monkeypatch.setenv(DESCRIPTION_ENV, str(tmp_path / "nowhere"))
    assert description_root() is None
    with pytest.raises(FileNotFoundError, match=DESCRIPTION_ENV):
        HandModel.load("right")
    (tmp_path / "desc" / "v2" / "models" / "urdf").mkdir(parents=True)
    monkeypatch.setenv(DESCRIPTION_ENV, str(tmp_path / "desc"))
    assert description_root() == tmp_path / "desc"


def test_the_rigs_are_beside_the_package_in_a_checkout_and_inside_it_installed(tmp_path, monkeypatch):
    here = Path(rig_config.__file__).resolve().parent
    assert Path(rig_config.rigs_dir()) == here.parent / "rigs"
    site = tmp_path / "site-packages" / "visual_calibration"
    (site / "rigs" / "v1" / "camera-rig").mkdir(parents=True)
    monkeypatch.setattr(rig_config, "__file__", str(site / "rig_config.py"))
    assert Path(rig_config.rigs_dir()) == site / "rigs"
    assert Path(rig_config.get_rig_path()) == site / "rigs" / "v1" / "camera-rig"


@pytest.fixture
def installed(tmp_path, monkeypatch):
    """The doctor as it runs from site-packages: no checkout, orca_core and orca-ui installed beside it."""
    site = tmp_path / "site-packages"
    (site / "orca_core").mkdir(parents=True)
    monkeypatch.setattr(doctor, "IN_CHECKOUT", False)
    monkeypatch.setattr(doctor, "EXPERIMENT", site)
    for env in (DESCRIPTION_ENV, "ORCA_FIRMWARE_REPO", "ORCA_UI"):
        monkeypatch.delenv(env, raising=False)
    versions = {"orca_core": "0.15.0", "orca_ui": "0.7.0"}
    monkeypatch.setattr(doctor.Probe, "version", lambda self, dist: versions.get(dist))
    return site, versions


def _probe(site, **kw):
    import os
    return doctor.Probe(**{"environ": dict(os.environ), "executable": "/venv/bin/python",
                           "orca_core_file": lambda: site / "orca_core" / "__init__.py", **kw})


def test_the_doctor_of_an_install_names_no_checkout(installed):
    site, versions = installed
    p = _probe(site)
    r = {x["name"]: x for x in doctor.run(["orcahand_description", "orca_core", "orca_ui", "firmware"], probe=p)}
    assert r["orcahand_description"]["status"] == "ok" and "shipped with orca_core" in r["orcahand_description"]["detail"]
    assert r["orca_core"]["status"] == "ok", r["orca_core"]
    assert r["orca_ui"] == {"name": "orca_ui", "status": "ok", "detail": "orca-ui 0.7.0 (installed)", "fix": ""}
    fw = r["firmware"]
    assert fw["status"] == "warn" and "ORCA_FIRMWARE_REPO names none" in fw["detail"]
    assert "export ORCA_FIRMWARE_REPO=" in fw["fix"]
    assert doctor._install_rig(p) == "uv pip install --python /venv/bin/python 'orca-core[rig]==0.15.0'"
    assert "setup_rig.sh" not in doctor._setup_rig() and doctor._here() == ""


def test_the_doctor_of_an_install_flags_a_foreign_orca_core_or_a_missing_ui(installed, monkeypatch):
    site, versions = installed
    p = _probe(site, orca_core_file=lambda: "/elsewhere/orca_core/__init__.py")
    r = doctor.run(["orca_core"], probe=p)[0]
    assert r["status"] == "error" and "not the one installed with this rig code" in r["detail"]
    assert r["fix"] == "uv pip install --python /venv/bin/python --reinstall orca-core==0.15.0"
    monkeypatch.setenv("ORCA_UI", "http://127.0.0.1:5077")        # a hand run's: the console's URL
    assert doctor.run(["orca_ui"], probe=_probe(site))[0]["status"] == "ok"
    versions.pop("orca_ui")
    r = doctor.run(["orca_ui"], probe=_probe(site))[0]
    assert r["status"] == "warn" and r["fix"] == "uv pip install --python /venv/bin/python 'orca-ui[rig]'"


def test_the_wheel_leaves_out_every_tracked_motor_calibration():
    """rigs/v1/camera-rig/turntable_calibration*.yaml is rig v1's own (its board, 9 Nov): pyproject's
    wheel `exclude` keeps it out, and only it (fnmatch, as the glob reads with hatch's `**`)."""
    import fnmatch
    try:
        import tomllib
    except ModuleNotFoundError:
        pytest.skip("no TOML parser (Python 3.10)")
    root = Path(rig_config.__file__).resolve().parents[3]
    if not (root / "pyproject.toml").is_file():
        pytest.skip("not a checkout")
    exclude = tomllib.loads((root / "pyproject.toml").read_text())["tool"]["hatch"]["build"]["targets"]["wheel"]["exclude"]
    rigs = root / "experiments" / "visual_calibration" / "rigs"
    for f in rigs.rglob("*.yaml"):
        rel = str(f.relative_to(root))
        out = any(fnmatch.fnmatch(rel, g) for g in exclude)
        assert out == f.name.startswith("turntable_calibration"), rel


def test_an_installed_rig_reads_only_its_own_calibrations(tmp_path, monkeypatch, orca_home):
    """Installed, a rig with no motor calibration of its own has none: never the one a wheel might
    still carry in visual_calibration/rigs (another rig's), as a checkout's left-behind file is read."""
    from visual_calibration import status
    tracked = Path(rig_config.get_rig_path())
    site = tmp_path / "site-packages" / "visual_calibration"
    rig_dir = site / "rigs" / "v1" / "camera-rig"
    shutil.copytree(tracked, rig_dir)
    (rig_dir / "turntable_calibration.yaml").write_text("calibrated_at: '2026-11-09T00:00:00'\nzero_in_turn_deg: 1.0\n"
                                                        "board: {usb_serial: FC95}\n")
    (rig_dir / "calibration.yaml").write_text("calibrated_at: '2026-11-09T00:00:00'\nhistory: []\n")
    assert rig_config.in_checkout()
    monkeypatch.setattr(rig_config, "__file__", str(site / "rig_config.py"))
    assert not rig_config.in_checkout() and Path(rig_config.get_rig_path()) == rig_dir
    rig = RigConfig.load(rig_id="rig-5")
    own = orca_home / "rigs" / "rig-5"
    assert rig.turntable_calibration_path == str(own / "turntable_calibration.yaml")
    assert rig.calibration_path == str(own / "calibration.yaml") and rig.load_calibration() == {}
    assert status._motor(rig)["status"] == "missing"
    monkeypatch.setattr(rig_config, "__file__", str(tracked.parents[2] / "visual_calibration" / "rig_config.py"))
    assert rig_config.in_checkout()                  # a checkout still reads the file left there, with a warning
    rig.path = str(rig_dir)
    assert rig.turntable_calibration_path == str(rig_dir / "turntable_calibration.yaml")
