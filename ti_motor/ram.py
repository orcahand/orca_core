"""Boot and operate the prepared dual-core RAM images."""

import argparse
from contextlib import ExitStack, contextmanager
import struct
import time

from ._dss import DSSClient
from ._ram_images import ENTRY, OUT, check_pair
from .controller import MotorController, _command, _connect


def _connect_halted(stack, port):
    client = DSSClient("127.0.0.1", port, timeout=70)
    stack.callback(client.close)
    _connect(client)
    if not _command(client, "inspect")["halted"]:
        raise RuntimeError("Expected an idle, halted core before staging or continuing")
    return client


def initialized_chunks(data):
    phoff, = struct.unpack_from("<I", data, 28)
    phsize, phnum = struct.unpack_from("<HH", data, 42)
    for i in range(phnum):
        kind, offset, _, address, size, *_ = struct.unpack_from("<8I", data, phoff + i * phsize)
        if kind != 1:
            continue
        for pos in range(0, size, 1024):
            part = data[offset + pos:offset + min(size, pos + 1024)]
            words = [str(word) for (word,) in struct.iter_unpack("<H", part)]
            yield address + pos // 2, ",".join(words)


def upload(client, core, image):
    path, data = image
    for address, values in initialized_chunks(data):
        _command(client, "writeDataArray", page=0, address=address, typeSize=16, values=values)
    # TI's ordinary program-load hook resets the target. Writing only checked RAM
    # segments allows CPU1 to retain ownership configuration during the CPU2 upload.
    return _command(client, "prepareRamEntry", program=str(path), entry=ENTRY[core], gate=core == "cpu1")


def stage(cpu1, cpu2, images):
    gate = upload(cpu1, "cpu1", images["cpu1"])["gateAddress"]
    _command(cpu1, "writeData", page=0, address=gate, typeSize=16, value=0)
    _command(cpu1, "runAsynch")
    time.sleep(0.3)
    _command(cpu1, "halt")
    if _command(cpu1, "ramStartupState", core="cpu1")["stage"] != 1:
        raise RuntimeError("CPU1 did not reach the RAM ownership gate; CPU2 upload skipped")
    upload(cpu2, "cpu2", images["cpu2"])
    if _command(cpu1, "ramStartupState", core="cpu1")["stage"] != 1:
        raise RuntimeError("CPU1 staging gate changed during CPU2 upload")
    print("Both RAM images verified on target. Both cores halted before drive initialization.")


def _initialize(cpu1, cpu2, images):
    # Recheck identity and state on continuation; a reset or power cycle invalidates staging.
    motor = MotorController(cpu1, images["cpu1"][0])
    _command(cpu2, "verifyProgram", program=str(images["cpu2"][0]))
    state = _command(cpu1, "ramStartupState", core="cpu1")
    pc1 = _command(cpu1, "inspect")["pc"]
    pc2 = _command(cpu2, "inspect")["pc"]
    if state["stage"] != 1 or not 0xA002 <= pc1 < 0x10000 or pc2 != ENTRY["cpu2"]:
        raise RuntimeError("Expected the staged CPU1 wait loop and CPU2 RAM entry")
    _command(cpu1, "writeData", page=0, address=state["address"], typeSize=16, value=2)
    _command(cpu1, "runAsynch")
    deadline = time.monotonic() + 15
    while _command(cpu1, "ramStartupState", core="cpu1")["stage"] != 3:
        if time.monotonic() >= deadline:
            raise RuntimeError("CPU1 did not finish board setup and issue RAM boot")
        time.sleep(0.15)
    cpu2_state = _command(cpu2, "inspect", haltedPcOnly=True)
    if cpu2_state["halted"]:
        if cpu2_state["pc"] != ENTRY["cpu2"]:
            raise RuntimeError("CPU2 stopped away from the verified RAM entry after boot")
        _command(cpu2, "runAsynch")
    deadline = time.monotonic() + 90
    while True:
        other = _command(cpu2, "ramStartupState", core="cpu2")
        if other["initialized"] == 1 and motor.get("flagInitializeDone") == 1:
            break
        if time.monotonic() >= deadline:
            raise RuntimeError("Both cores did not finish offset calibration and initialization")
        time.sleep(0.25)
    first = motor.get("ISRCount")
    time.sleep(0.25)
    second = motor.get("ISRCount")
    if first == second or other["isr"] == _command(cpu2, "ramStartupState", core="cpu2")["isr"]:
        raise RuntimeError("Expected interrupt counters to advance on both cores")
    values = {key: motor.get(key) for key in
              ("flagEnableRunAndIdentify", "faultMtrNow", "faultMtrUse", "VdcBus_V", "maxCurrent_A")}
    print(f"M1 ISR {first} -> {second}. Idle readings: {values}", flush=True)
    if any(values[key] != 0 for key in ("flagEnableRunAndIdentify", "faultMtrNow", "faultMtrUse")):
        raise RuntimeError("M1 must be stopped and fault-free before control")
    if not (0 < values["maxCurrent_A"] <= 0.30001):
        raise RuntimeError("M1 current limit is outside the prepared profile")
    return motor


@contextmanager
def open_ram_motor(*, directory=OUT, port=4444, restore_settings=False):
    """Initialize a staged session and hold both core connections until exit."""
    images = check_pair(directory)
    with ExitStack() as stack:
        cpu1 = _connect_halted(stack, port)
        cpu2 = _connect_halted(stack, port + 1)
        motor = _initialize(cpu1, cpu2, images)
        with motor._session(restore_settings=restore_settings):
            yield motor


def main():
    from .cli import run_console, run_easy_controls

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["stage", "controls", "easy"])
    parser.add_argument("--port", type=int, default=4444)
    parser.add_argument("--directory", default=OUT)
    args = parser.parse_args()
    if args.action != "stage":
        console = run_easy_controls if args.action == "easy" else run_console
        with open_ram_motor(directory=args.directory, port=args.port, restore_settings=True) as motor:
            console(motor)
    else:
        images = check_pair(args.directory)
        with ExitStack() as stack:
            cpu1 = _connect_halted(stack, args.port)
            cpu2 = _connect_halted(stack, args.port + 1)
            stage(cpu1, cpu2, images)
