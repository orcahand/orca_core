"""The Mac's solve worker holds the Mac awake itself while it runs (remote_worker.keep_awake: caffeinate
-ims -w <its pid>, macOS only) and warns when the Mac runs on battery (power_source, watch_power)."""
import subprocess

from hand_study import remote_worker as rw

BATTERY = "Now drawing from 'Battery Power'\n -InternalBattery-0 (id=1)\t80%; discharging; 3:10 remaining present: true\n"
AC = "Now drawing from 'AC Power'\n -InternalBattery-0 (id=1)\t100%; charged; 0:00 remaining present: true\n"


def test_on_macos_caffeinate_holds_it_awake_until_the_worker_ends_and_says_so(capsys):
    started = []
    proc = rw.keep_awake("darwin", which=lambda name: "/usr/bin/caffeinate",
                         popen=lambda cmd, **kw: started.append(cmd) or "proc", pid=4242)
    assert proc == "proc" and started == [["/usr/bin/caffeinate", "-ims", "-w", "4242"]]
    assert "-d" not in started[0][1], "the display may sleep"
    out = capsys.readouterr().out.strip().splitlines()
    assert len(out) == 1 and "holding this Mac awake" in out[0] and "closing the lid still sleeps it" in out[0]


def test_elsewhere_or_without_caffeinate_nothing_is_started(capsys):
    called = []
    assert rw.keep_awake("linux", which=lambda n: "/usr/bin/caffeinate", popen=lambda *a, **k: called.append(a)) is None
    assert called == [] and capsys.readouterr().out == ""
    assert rw.keep_awake("darwin", which=lambda n: None, popen=lambda *a, **k: called.append(a)) is None
    assert called == [] and "no caffeinate" in capsys.readouterr().out


def test_the_power_source_is_read_from_pmset_and_a_failure_is_no_answer():
    ran = lambda out: (lambda cmd, **kw: subprocess.CompletedProcess(cmd, 0, stdout=out))
    assert rw.power_source(ran(BATTERY)) == "Battery Power" and rw.power_source(ran(AC)) == "AC Power"
    assert rw.power_source(ran("")) is None

    def missing(cmd, **kw):
        raise FileNotFoundError("pmset")
    assert rw.power_source(missing) is None


def test_on_battery_it_warns_at_once_and_again_after_a_return_to_ac(capsys):
    seen = iter(["Battery Power", "Battery Power", "AC Power", "Battery Power", None])
    rw.watch_power("darwin", source=lambda: next(seen), sleep=lambda s: None, rounds=5)
    out = [line.split(" ", 1)[1] for line in capsys.readouterr().out.strip().splitlines()]
    assert out == [rw.power_warning("Battery Power"), "this Mac runs on AC Power again", rw.power_warning("Battery Power")]
    assert "plug in the power adapter" in out[0]
    rw.watch_power("darwin", source=lambda: "AC Power", sleep=lambda s: None, rounds=3)
    rw.watch_power("linux", source=lambda: 1 / 0, rounds=1)
    assert capsys.readouterr().out == "", "on AC power, or off macOS: nothing said"
