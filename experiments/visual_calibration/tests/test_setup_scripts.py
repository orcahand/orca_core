"""setup_rig.sh and rig-console.sh on a fake layout of checkouts, under macOS's bash 3.2: the
checkouts and branches it finds, where it stops, and the paths the console starts with."""
import os
import pwd
import re
import shutil
import subprocess
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parents[1]
BASH = "/bin/bash" if Path("/bin/bash").exists() else shutil.which("bash")
BRANCHES = {"orca_core": "internal/rig-calibration", "orca_ui": "internal/rig-calibration",
            "orca_firmware": "wip/fw4-assembler", "orcahand_description": "main"}

pytestmark = pytest.mark.skipif(BASH is None or shutil.which("git") is None, reason="needs bash and git")


def layout(tmp_path, branches=BRANCHES, skip=()):
    """Checkouts side by side (empty git repos on their branches), the scripts in orca_core's."""
    for name, branch in branches.items():
        if name in skip:
            continue
        d = tmp_path / name
        d.mkdir()
        subprocess.run(["git", "init", "-q", "-b", branch, str(d)], check=True)
    exp = tmp_path / "orca_core" / "experiments" / "visual_calibration"
    exp.mkdir(parents=True)
    for script in ("setup_rig.sh", "rig-console.sh"):
        shutil.copy(HERE / script, exp / script)
    if "orca_ui" not in skip:
        (tmp_path / "orca_ui" / "dev").write_text("#!/bin/sh\nexit 0\n")
    return exp


def fake_tool(bin_dir: Path, name: str, body: str) -> None:
    bin_dir.mkdir(parents=True, exist_ok=True)
    (bin_dir / name).write_text("#!/bin/sh\n" + body + "\n")
    (bin_dir / name).chmod(0o755)


def run(script, tmp_path, *args, env=None):
    e = {k: v for k, v in os.environ.items() if not k.startswith(("ORCA_", "ORCAHAND"))}
    e["PATH"] = f"{tmp_path / 'bin'}:{e['PATH']}"
    return subprocess.run([BASH, str(script), *args], capture_output=True, text=True, env={**e, **(env or {})},
                          timeout=60)


def test_both_scripts_parse_under_bash_3_2_and_setup_explains_itself():
    for script in ("setup_rig.sh", "rig-console.sh"):
        assert subprocess.run([BASH, "-n", str(HERE / script)]).returncode == 0
        assert os.access(HERE / script, os.X_OK)
    out = subprocess.run([BASH, str(HERE / "setup_rig.sh"), "--help"], capture_output=True, text=True)
    assert out.returncode == 0 and "--no-firmware" in out.stdout and "rig-console.sh" in out.stdout
    bad = subprocess.run([BASH, str(HERE / "setup_rig.sh"), "--nope"], capture_output=True, text=True)
    assert bad.returncode == 2 and "unknown option --nope" in bad.stderr


def test_setup_stops_at_a_missing_checkout(tmp_path):
    exp = layout(tmp_path, skip=("orca_ui",))
    fake_tool(tmp_path / "bin", "uv", 'echo "uv 0.0.0"')
    r = run(exp / "setup_rig.sh", tmp_path)
    assert r.returncode == 1 and f"orca_ui: no git checkout at {tmp_path / 'orca_ui'}" in r.stderr


@pytest.mark.parametrize("repo", ["orca_core", "orca_ui"])
def test_orca_core_and_orca_ui_on_any_branch_go_on(tmp_path, repo):
    """3 Dec: assemblers set up from the branch the Pi deploys (scratch/pi-rig, renamed when pushed)."""
    exp = layout(tmp_path, branches={**BRANCHES, repo: "scratch/pi-rig"})
    fake_tool(tmp_path / "bin", "uv", f'echo "$*" >> {tmp_path / "uv.calls"}; case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    r = run(exp / "setup_rig.sh", tmp_path, "--no-firmware")
    assert f"ok    {repo} at {tmp_path / repo} (scratch/pi-rig, no commit)" in r.stdout
    assert r.returncode == 1 and "uv sync in" in r.stderr                    # went on to the environment


def commit(repo: Path, change: str | None = None) -> str:
    """A commit in a fake checkout (a tracked file `f`); its hash."""
    (repo / "f").write_text(change or "one\n")
    git = ["git", "-C", str(repo), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run([*git, "add", "f"], check=True)
    subprocess.run([*git, "commit", "-q", "-m", "x"], check=True)
    return subprocess.run([*git, "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()


def fake_pi(tmp_path, deployed: str | None) -> None:
    """ssh: logs its arguments; prints `deployed` as the Pi's ~/rig/DEPLOYED (None: the connection fails)."""
    body = f'echo "$*" >> {tmp_path / "ssh.calls"}; '
    body += "exit 255" if deployed is None else f"printf '%s' '{deployed}'"
    fake_tool(tmp_path / "bin", "ssh", body)


def deployed(code: str) -> str:
    return f"ORCA_RIG_CODE={code}\nORCA_RIG_UI=abc\nDEPLOYED_AT=2026-12-03T20:00:00+0100\n"


def test_with_pi_orca_core_at_the_deployed_commit_goes_on_and_prints_the_worker(tmp_path):
    exp = layout(tmp_path, branches={**BRANCHES, "orca_core": "scratch/pi-rig"})
    head = commit(tmp_path / "orca_core")
    fake_pi(tmp_path, deployed(head))
    fake_tool(tmp_path / "bin", "uv", 'case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    r = run(exp / "setup_rig.sh", tmp_path, "--pi", "orca@192.0.2.10", "--ssh", "ssh -o HostKeyAlias=orca-pi.local",
            "--no-firmware")
    assert f"ok    orca_core is at the commit orca@192.0.2.10 deployed ({head[:12]})" in r.stdout
    assert (tmp_path / "ssh.calls").read_text() == ("-o HostKeyAlias=orca-pi.local -o BatchMode=yes -o ConnectTimeout=10 "
                                                     "orca@192.0.2.10 cat ~/rig/DEPLOYED\n")
    assert r.returncode == 1 and "uv sync in" in r.stderr                    # went on to the environment
    (tmp_path / "orca_core" / "untracked").write_text("")                    # untracked files do not count
    assert "is at the commit" in run(exp / "setup_rig.sh", tmp_path, "--pi", "orca@pi", "--no-firmware").stdout


@pytest.mark.parametrize("case", ["other_commit", "local_changes", "no_ssh", "dirty_deploy", "no_code"])
def test_with_pi_anything_but_the_deployed_commit_stops_before_anything_changes(tmp_path, case):
    exp = layout(tmp_path)
    head = commit(tmp_path / "orca_core")
    fake_pi(tmp_path, {"other_commit": deployed("0123456789abcdef0123456789abcdef01234567"),
                       "local_changes": deployed(head), "no_ssh": None, "dirty_deploy": deployed(head + "-dirty"),
                       "no_code": "DEPLOYED_AT=x\n"}[case])
    if case == "local_changes":
        (tmp_path / "orca_core" / "f").write_text("changed\n")
    fake_tool(tmp_path / "bin", "uv", f'echo "$*" >> {tmp_path / "uv.calls"}; echo "uv 0.0.0"')
    r = run(exp / "setup_rig.sh", tmp_path, "--pi", "orca@pi")
    assert r.returncode == 1 and "nothing was changed" in r.stderr.lower()
    assert (tmp_path / "uv.calls").read_text().split() == ["--version"]        # no uv sync, no install
    said = {"other_commit": f"is at {head}, orca@pi runs 0123456789abcdef", "local_changes": "has local changes",
            "no_ssh": "could not read ~/rig/DEPLOYED on orca@pi", "dirty_deploy": "deployed with local changes",
            "no_code": "names no ORCA_RIG_CODE"}[case]
    assert said in r.stderr


def test_without_pi_local_changes_in_orca_core_are_a_warning(tmp_path):
    exp = layout(tmp_path)
    commit(tmp_path / "orca_core")
    (tmp_path / "orca_core" / "f").write_text("changed\n")
    fake_tool(tmp_path / "bin", "uv", 'case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    r = run(exp / "setup_rig.sh", tmp_path, "--no-firmware")
    assert "WARN  orca_core at" in r.stdout and "has local changes: a solve worker refuses them" in r.stdout
    assert r.returncode == 1 and "uv sync in" in r.stderr
    assert not (tmp_path / "ssh.calls").exists()


def test_pi_and_ssh_need_a_value():
    for args in (["--pi"], ["--ssh"], ["--pi", "--no-firmware"]):
        r = subprocess.run([BASH, str(HERE / "setup_rig.sh"), *args], capture_output=True, text=True)
        assert r.returncode == 2 and f"{args[0]} needs a value" in r.stderr


def test_the_optional_checkouts_on_another_branch_are_warnings(tmp_path):
    exp = layout(tmp_path, branches={**BRANCHES, "orcahand_description": "v1-fix"}, skip=("orca_firmware",))
    fake_tool(tmp_path / "bin", "uv", 'case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    r = run(exp / "setup_rig.sh", tmp_path, "--no-firmware")
    assert f"ok    orca_core at {tmp_path / 'orca_core'} (internal/rig-calibration, no commit)" in r.stdout
    assert "WARN  orcahand_description at" in r.stdout and "is on 'v1-fix', not main" in r.stdout
    assert "WARN  orca_firmware: no git checkout" in r.stdout
    assert r.returncode == 1 and "uv sync in" in r.stderr                    # went on to the environment


def test_setup_needs_no_orcahand_description_checkout(tmp_path):
    """orca_core ships a pinned copy of the hand model: without the checkout, setup goes on with it; an
    ORCAHAND_DESCRIPTION that names no checkout stops it before anything changes."""
    exp = layout(tmp_path, skip=("orcahand_description",))
    fake_tool(tmp_path / "bin", "uv", f'echo "$*" >> {tmp_path / "uv.calls"}; case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    r = run(exp / "setup_rig.sh", tmp_path, "--no-firmware")
    assert f"ok    hand model: the copy orca_core ships ({exp / 'visual_calibration' / 'hand_description'}; " in r.stdout
    assert "orcahand_description is needed" not in r.stderr and "orcahand_description: no git checkout" not in r.stdout
    assert r.returncode == 1 and "uv sync in" in r.stderr                    # went on to the environment
    (tmp_path / "uv.calls").unlink()
    r = run(exp / "setup_rig.sh", tmp_path, "--no-firmware", env={"ORCAHAND_DESCRIPTION": str(tmp_path / "nowhere")})
    assert r.returncode == 1 and f"ORCAHAND_DESCRIPTION={tmp_path / 'nowhere'} is no orcahand_description checkout" in r.stderr
    assert "unset it to use the hand model orca_core ships" in r.stderr
    assert (tmp_path / "uv.calls").read_text().split() == ["--version"]        # no uv sync, no install



def test_a_relative_named_hand_model_is_taken_from_the_callers_folder_by_both(tmp_path, monkeypatch):
    """rig-console.sh changes to orca_ui's folder before it starts the console: a relative ORCAHAND_DESCRIPTION
    is made absolute from the caller's folder first, as setup_rig.sh does, so both take or refuse the same."""
    exp = layout(tmp_path, skip=("orcahand_description",))
    fake_tool(tmp_path / "bin", "uv", 'case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    venv = tmp_path / "orca_ui" / ".venv" / "bin"
    core = tmp_path / "orca_core" / "orca_core"
    core.mkdir()
    fake_tool(venv, "python", f'[ "$1" = -c ] && {{ echo "{core.resolve()}"; exit 0; }}\n'
                              'env | grep -E "^ORCAHAND" | sort')
    (tmp_path / "model" / "v2" / "models" / "urdf").mkdir(parents=True)
    monkeypatch.chdir(tmp_path)
    here = Path(os.getcwd())
    setup = run(exp / "setup_rig.sh", tmp_path, "--no-firmware", env={"ORCAHAND_DESCRIPTION": "model"})
    console = run(exp / "rig-console.sh", tmp_path, env={"ORCAHAND_DESCRIPTION": "model"})
    assert f"ok    orcahand_description at {here / 'model'} (ORCAHAND_DESCRIPTION; not a git checkout)" in setup.stdout
    assert console.returncode == 0 and f"ORCAHAND_DESCRIPTION={here / 'model'}\n" in console.stdout
    setup = run(exp / "setup_rig.sh", tmp_path, "--no-firmware", env={"ORCAHAND_DESCRIPTION": "nope"})
    console = run(exp / "rig-console.sh", tmp_path, env={"ORCAHAND_DESCRIPTION": "nope"})
    said = f"ORCAHAND_DESCRIPTION={here / 'nope'} is no orcahand_description checkout (no v2/models/urdf)"
    assert setup.returncode == console.returncode == 1 and said in setup.stderr and said in console.stderr

@pytest.mark.parametrize("branch, line", [("wip/fw4-assembler", "ok    orca_firmware at"), ("main", "ok    orca_firmware at"),
                                          ("old-store-branch", "WARN  orca_firmware at")])
def test_the_firmware_is_the_assemblers_branch_or_main(tmp_path, branch, line):
    exp = layout(tmp_path, branches={**BRANCHES, "orca_firmware": branch})
    fake_tool(tmp_path / "bin", "uv", 'case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    r = run(exp / "setup_rig.sh", tmp_path, "--no-firmware")
    assert f"{line} {tmp_path / 'orca_firmware'}" in r.stdout
    if line.startswith("WARN"):
        assert f"not wip/fw4-assembler:   git -C {tmp_path / 'orca_firmware'} switch wip/fw4-assembler" in r.stdout
    assert "has no tools/bench/cal_store.py (no FW 4 yet)" in r.stdout              # the fake checkouts are empty
    (tmp_path / "orca_firmware" / "tools" / "bench").mkdir(parents=True)
    (tmp_path / "orca_firmware" / "tools" / "bench" / "cal_store.py").write_text("")
    assert "has no tools/bench/cal_store.py" not in run(exp / "setup_rig.sh", tmp_path, "--no-firmware").stdout


def test_setup_without_uv_says_how_to_install_it(tmp_path):
    exp = layout(tmp_path)
    r = run(exp / "setup_rig.sh", tmp_path, env={"PATH": "/usr/bin:/bin"})
    if shutil.which("uv", path="/usr/bin:/bin"):
        pytest.skip("uv is installed system-wide")
    assert r.returncode == 1 and "uv not found: curl -LsSf https://astral.sh/uv/install.sh" in r.stderr


def test_the_console_starts_from_orca_uis_environment_with_the_rigs_paths(tmp_path):
    exp = layout(tmp_path)
    r = run(exp / "rig-console.sh", tmp_path)
    assert r.returncode == 1 and "run" in r.stderr and "setup_rig.sh first" in r.stderr
    venv = tmp_path / "orca_ui" / ".venv" / "bin"
    core = tmp_path / "orca_core" / "orca_core"
    core.mkdir()
    fake_tool(venv, "python", f'[ "$1" = -c ] && {{ echo "${{FAKE_CORE:-{core.resolve()}}}"; exit 0; }}\n'
                              'echo "pwd=$(pwd) args=$*"; env | grep -E "^ORCA" | sort')
    r = run(exp / "rig-console.sh", tmp_path, env={"FAKE_CORE": "/site-packages/orca_core"})
    assert r.returncode == 1 and "imports orca_core from '/site-packages/orca_core'" in r.stderr
    assert "re-run" in r.stderr and "setup_rig.sh" in r.stderr and "pwd=" not in r.stdout
    r = run(exp / "rig-console.sh", tmp_path, "--research-ui", env={"ORCA_FIRMWARE_REPO": "/elsewhere"})
    assert r.returncode == 0
    assert f"pwd={(tmp_path / 'orca_ui').resolve()} args=-m orca_ui --research-ui" in r.stdout
    assert f"ORCA_VISUAL_CALIBRATION={exp}" in r.stdout
    assert f"ORCAHAND_DESCRIPTION={tmp_path / 'orcahand_description'}" in r.stdout
    assert "ORCA_FIRMWARE_REPO" not in r.stdout                  # no cal_store.py there: no "Write to board"
    (tmp_path / "orca_firmware" / "tools" / "bench").mkdir(parents=True)
    (tmp_path / "orca_firmware" / "tools" / "bench" / "cal_store.py").write_text("")
    r = run(exp / "rig-console.sh", tmp_path)
    assert f"ORCA_FIRMWARE_REPO={tmp_path / 'orca_firmware'}" in r.stdout
    shutil.rmtree(tmp_path / "orcahand_description")                    # no checkout: the hand model orca_core ships
    r = run(exp / "rig-console.sh", tmp_path)
    assert r.returncode == 0 and "ORCAHAND_DESCRIPTION" not in r.stdout
    named = tmp_path / "model"
    r = run(exp / "rig-console.sh", tmp_path, env={"ORCAHAND_DESCRIPTION": str(named)})
    assert r.returncode == 1 and "pwd=" not in r.stdout                  # named without the hand model: refused,
    assert f"ORCAHAND_DESCRIPTION={named} is no orcahand_description checkout (no v2/models/urdf)" in r.stderr   # as setup
    (named / "v2" / "models" / "urdf").mkdir(parents=True)
    r = run(exp / "rig-console.sh", tmp_path, env={"ORCAHAND_DESCRIPTION": str(named)})
    assert r.returncode == 0 and f"ORCAHAND_DESCRIPTION={named}" in r.stdout          # named: taken as it is


def test_setup_and_the_console_take_the_same_named_hand_model(tmp_path):
    """An ORCAHAND_DESCRIPTION with the hand model (v2/models/urdf) is taken by both, git checkout or not; one
    without it stops both."""
    exp = layout(tmp_path, skip=("orcahand_description",))
    fake_tool(tmp_path / "bin", "uv", 'case "$1" in --version) echo "uv 0.0.0";; *) exit 1;; esac')
    venv = tmp_path / "orca_ui" / ".venv" / "bin"
    core = tmp_path / "orca_core" / "orca_core"
    core.mkdir()
    fake_tool(venv, "python", f'[ "$1" = -c ] && {{ echo "{core.resolve()}"; exit 0; }}\n'
                              'env | grep -E "^ORCAHAND" | sort')
    named = tmp_path / "model"
    for has_model in (False, True):
        if has_model:
            (named / "v2" / "models" / "urdf").mkdir(parents=True)
        setup = run(exp / "setup_rig.sh", tmp_path, "--no-firmware", env={"ORCAHAND_DESCRIPTION": str(named)})
        console = run(exp / "rig-console.sh", tmp_path, env={"ORCAHAND_DESCRIPTION": str(named)})
        refused = "is no orcahand_description checkout (no v2/models/urdf)"
        assert (refused in setup.stderr) == (refused in console.stderr) == (not has_model)
        assert (console.returncode == 0) == has_model
        if has_model:
            assert f"ok    orcahand_description at {named} (ORCAHAND_DESCRIPTION; not a git checkout)" in setup.stdout
            assert f"ORCAHAND_DESCRIPTION={named}" in console.stdout


def fake_pi_shell(tmp_path) -> tuple[Path, Path]:
    """An ssh that runs its command here, in a fake Pi's home: deploy.sh's rsyncs and commands land there."""
    home = tmp_path / "pi"
    fake_tool(home / "rig" / "venv" / "bin", "python", "exit 0")             # cal_store.py --help runs
    (home / "rig" / "rig.env").write_text(f"ORCA_HOME={tmp_path / 'no-orca-home'}\n")   # the preflight stops at once
    fake_tool(tmp_path / "bin", "pissh",
              'while :; do case "$1" in -l|-o|-i|-p) shift 2;; -*) shift;; *) break;; esac; done; shift\n'
              f'cd {home} && HOME={home} exec /bin/sh -c "$*"')
    return tmp_path / "bin" / "pissh", home


def test_deploy_ships_the_tracked_files_only(tmp_path):
    """Only tracked files go to the Pi, so no untracked or ignored module runs there under a clean
    ORCA_RIG_CODE (an uncommitted change to a tracked file: shipped, and said -dirty)."""
    core = tmp_path / "orca_core"
    pi_dir = core / "experiments" / "visual_calibration" / "pi"
    pi_dir.mkdir(parents=True)
    for script in ("deploy.sh", "orca-rig-console", "rig-remote", "ship-check", "rig.env"):
        shutil.copy2(HERE / "pi" / script, pi_dir / script)
    (core / "kept.py").write_text("one\n")
    (core / ".gitignore").write_text("ignored.py\n")
    subprocess.run(["git", "init", "-q", "-b", "rig", str(core)], check=True)
    git = ["git", "-C", str(core), "-c", "user.name=t", "-c", "user.email=t@t"]
    subprocess.run([*git, "add", "-A"], check=True)
    subprocess.run([*git, "commit", "-q", "-m", "x"], check=True)
    head = subprocess.run([*git, "rev-parse", "HEAD"], check=True, capture_output=True, text=True).stdout.strip()
    (core / "stray.py").write_text("untracked\n")
    (core / "ignored.py").write_text("ignored\n")
    ui, fw = tmp_path / "orca_ui", tmp_path / "orca_firmware"
    for f in (ui / "orca_ui" / "__init__.py", ui / "orca_ui" / "webui" / "index.html",
              fw / "tools" / "bench" / "cal_store.py", fw / "oh_board" / "2_firmware" / "provision.py"):
        f.parent.mkdir(parents=True, exist_ok=True)
        f.write_text("")
    ssh, home = fake_pi_shell(tmp_path)
    shipped = home / "rig" / "code" / "orca_core"
    shipped.mkdir(parents=True)
    (shipped / "old_module.py").write_text("from an earlier deploy\n")

    def deploy():
        r = run(pi_dir / "deploy.sh", tmp_path, "--pi", "orca@deploy-test.invalid", "--ui", str(ui), "--firmware",
                str(fw), "--ssh", str(ssh), "--no-install", "--force")
        assert r.returncode == 0, r.stdout + r.stderr
        return dict(line.split("=", 1) for line in (home / "rig" / "DEPLOYED").read_text().splitlines())

    assert deploy()["ORCA_RIG_CODE"] == head
    assert (shipped / "kept.py").read_text() == "one\n" and (shipped / "experiments/visual_calibration/pi/deploy.sh").exists()
    assert not (shipped / "stray.py").exists() and not (shipped / "ignored.py").exists()
    assert not (shipped / "old_module.py").exists(), "--delete'd as before"
    assert sorted(p.name for p in (home / "rig" / "bin").iterdir()) == ["orca-rig-console", "rig-remote", "ship-check"]
    (core / "kept.py").write_text("two\n")
    assert deploy()["ORCA_RIG_CODE"] == head + "-dirty"
    assert (shipped / "kept.py").read_text() == "two\n" and not (shipped / "stray.py").exists()


def test_the_pis_ship_check_takes_both_option_forms_the_rigs_port_and_paths_from_where_it_started(tmp_path):
    """pi/ship-check on a fake rig: the console's URL from rig.env's PORT, --dump in either form reads a dump,
    relative paths are taken from where it was started, and --port never reaches Python."""
    rig, work, home = tmp_path / "rig", tmp_path / "work", tmp_path / "home"
    exp = rig / "code" / "orca_core" / "experiments" / "visual_calibration"
    exp.mkdir(parents=True)
    work.mkdir()
    (rig / "rig.env").write_text(f"ORCA_HOME={tmp_path / 'orca_home'}\nPORT=5002\n")
    fake_tool(rig / "venv" / "bin", "python", 'echo "pwd=$(pwd)"; for a in "$@"; do echo "$a"; done')
    script = HERE / "pi" / "ship-check"
    assert subprocess.run([BASH, "-n", str(script)]).returncode == 0 and os.access(script, os.X_OK)
    console = ["--console", "http://127.0.0.1:5002"]

    def call(*given):
        return subprocess.run([BASH, str(script), *given], capture_output=True, text=True, cwd=work, timeout=60,
                              env={"PATH": os.environ["PATH"], "HOME": str(home), "RIG_DIR": str(rig)})

    def args(*given):
        r = call(*given)
        assert r.returncode == 0, r.stderr
        lines = r.stdout.splitlines()
        assert lines[:3] == [f"pwd={exp}", "-m", "hand_study.ship_check"], lines
        return lines[3:]

    assert args() == console
    assert args("--console") == console and args("--console", "--json") == [*console, "--json"]
    assert args("--console", "http://192.0.2.10:5001") == ["--console", "http://192.0.2.10:5001"]
    assert args("--console=http://192.0.2.10:5001") == ["--console=http://192.0.2.10:5001"]
    assert args("--dump=dumps/X.bin") == [f"--dump={work}/dumps/X.bin"]
    assert args("--dump", "/abs/X.bin", "--hand-dir", "hands/ser-0000", "--runs=runs", "--runs", "~/more",
                "--orca-home", "o") == ["--dump", "/abs/X.bin", "--hand-dir", f"{work}/hands/ser-0000",
                                        f"--runs={work}/runs", "--runs", f"{home}/more", "--orca-home", f"{work}/o"]
    assert args("--expect-bid", "0123456789ABCDEF") == [*console, "--expect-bid", "0123456789ABCDEF"]
    # an option without its value is passed on as it is, for Python to refuse; the next option stays one
    assert args("--dump", "--json") == ["--dump", "--json"]
    assert args("--hand-dir", "--json") == [*console, "--hand-dir", "--json"] and args("--runs") == [*console, "--runs"]
    for refused in (["--port", "/dev/cu.usbmodemXXXX"], ["--port=/dev/cu.usbmodemXXXX"]):
        r = call(*refused)
        assert r.returncode == 2 and "--port is refused" in r.stderr and r.stdout == ""


def test_the_pis_ship_check_takes_a_path_from_another_users_home_and_refuses_one_it_cannot_find(tmp_path):
    rig, home = tmp_path / "rig", tmp_path / "home"
    (rig / "code" / "orca_core" / "experiments" / "visual_calibration").mkdir(parents=True)
    (rig / "rig.env").write_text(f"ORCA_HOME={tmp_path / 'orca_home'}\nPORT=5002\n")
    fake_tool(rig / "venv" / "bin", "python", 'for a in "$@"; do echo "$a"; done')

    def call(*given):
        return subprocess.run([BASH, str(HERE / "pi" / "ship-check"), *given], capture_output=True, text=True,
                              cwd=tmp_path, timeout=60, env={"PATH": os.environ["PATH"], "HOME": str(home),
                                                             "RIG_DIR": str(rig)})
    try:
        me = pwd.getpwuid(os.getuid())
    except KeyError:
        me = None
    if me is not None and re.fullmatch(r"[A-Za-z0-9._][A-Za-z0-9._-]*", me.pw_name):
        r = call(f"--dump=~{me.pw_name}/X.bin", "--runs", f"~{me.pw_name}")
        assert r.returncode == 0 and r.stdout.splitlines()[2:] == [f"--dump={me.pw_dir}/X.bin", "--runs", me.pw_dir]
    for given, says in ((["--dump", "~no-such-user-0000/X.bin"], "there is no user no-such-user-0000 here"),
                        (["--dump=~a;b/X.bin"], "does not start with a user's home"),
                        (["--runs", "~-/x"], "does not start with a user's home")):
        r = call(*given)
        assert r.returncode == 2 and says in r.stderr and r.stdout == "", r


def test_the_worker_runs_with_the_checkout_s_venv_and_the_shipped_hand_model(tmp_path):
    """Started as its header says (no ORCA_PYTHON), the worker runs with the checkout's .venv (the README's),
    else orca_ui's, and always with the shipped hand model, as on the Pi: an exported ORCAHAND_DESCRIPTION
    would make the Pi refuse every result."""
    exp = tmp_path / "orca_core" / "experiments" / "visual_calibration"
    exp.mkdir(parents=True)
    shutil.copy2(HERE / "orca-rig-worker", exp / "orca-rig-worker")
    assert subprocess.run([BASH, "-n", str(exp / "orca-rig-worker")]).returncode == 0
    say = 'echo "py=$0 description=${ORCAHAND_DESCRIPTION:-unset} pwd=$(pwd) args=$*"'
    r = run(exp / "orca-rig-worker", tmp_path, "--pi", "orca-pi.local")
    assert r.returncode == 1 and "no Python with the rig's packages" in r.stderr
    fake_tool(tmp_path / "orca_ui" / ".venv" / "bin", "python", say)
    r = run(exp / "orca-rig-worker", tmp_path, "--pi", "orca-pi.local")
    assert r.stdout.startswith(f"py={tmp_path / 'orca_ui' / '.venv' / 'bin' / 'python'} "), "setup_rig.sh's, as before"
    fake_tool(tmp_path / "orca_core" / ".venv" / "bin", "python", say)
    r = run(exp / "orca-rig-worker", tmp_path, "--pi", "orca-pi.local", env={"ORCAHAND_DESCRIPTION": "/elsewhere"})
    assert r.returncode == 0, r.stderr
    assert r.stdout.strip() == (f"py={tmp_path / 'orca_core' / '.venv' / 'bin' / 'python'} description=unset "
                                f"pwd={exp} args=-m hand_study.remote_worker --pi orca-pi.local")
    r = run(exp / "orca-rig-worker", tmp_path, env={"ORCA_PYTHON": str(tmp_path / "orca_ui" / ".venv" / "bin" / "python")})
    assert r.stdout.startswith(f"py={tmp_path / 'orca_ui' / '.venv' / 'bin' / 'python'} ")
