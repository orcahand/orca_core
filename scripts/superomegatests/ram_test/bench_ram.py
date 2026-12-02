"""Stage both RAM images, or continue a staged session into motor initialization."""

import argparse
from contextlib import ExitStack
from pathlib import Path
import struct
import subprocess
import sys
import time

from check_images import ENTRY, check_pair

SCRIPTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SCRIPTS))
from DSSClient import DSSClient
import omegasuperultimateamazingsuperbextraviganttests as motor


def call(client, name, **fields):
    reply = client.execute(dict(name=name, **fields))
    if reply.get("status") != "OK":
        raise RuntimeError(f"{name}: {reply.get('message', reply)}")
    return reply


def connect(stack, port):
    client = DSSClient("127.0.0.1", port, timeout=70)
    client.open()
    stack.callback(client.close)
    result = client.execute({"name": "connect"})
    if result.get("status") != "OK" and "already connected" not in result.get("message", "").lower():
        raise RuntimeError(str(result))
    if not call(client, "inspect")["halted"]:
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
        call(client, "writeDataArray", page=0, address=address, typeSize=16, values=values)
    # TI's ordinary program-load hook resets the target. Writing only checked RAM
    # segments allows CPU1 to retain ownership configuration during the CPU2 upload.
    return call(client, "prepareRamEntry", program=str(path), entry=ENTRY[core], gate=core == "cpu1")


def stage(cpu1, cpu2, images):
    gate = upload(cpu1, "cpu1", images["cpu1"])["gateAddress"]
    call(cpu1, "writeData", page=0, address=gate, typeSize=16, value=0)
    call(cpu1, "runAsynch")
    time.sleep(0.3)
    call(cpu1, "halt")
    if call(cpu1, "ramStartupState", core="cpu1")["stage"] != 1:
        raise RuntimeError("CPU1 did not reach the RAM ownership gate; CPU2 upload skipped")
    upload(cpu2, "cpu2", images["cpu2"])
    if call(cpu1, "ramStartupState", core="cpu1")["stage"] != 1:
        raise RuntimeError("CPU1 staging gate changed during CPU2 upload")
    print("Both RAM images verified on target. Both cores halted before drive initialization.")


def controls(cpu1, cpu2, images, port):
    # Recheck identity and state on continuation; a reset or power cycle invalidates staging.
    motor.verify_firmware(cpu1, images["cpu1"][0])
    call(cpu2, "verifyProgram", program=str(images["cpu2"][0]))
    state = call(cpu1, "ramStartupState", core="cpu1")
    pc1 = call(cpu1, "inspect")["pc"]
    pc2 = call(cpu2, "inspect")["pc"]
    if state["stage"] != 1 or not 0xA002 <= pc1 < 0x10000 or pc2 != ENTRY["cpu2"]:
        raise RuntimeError("Expected the staged CPU1 wait loop and CPU2 RAM entry")
    call(cpu1, "writeData", page=0, address=state["address"], typeSize=16, value=2)
    call(cpu1, "runAsynch")
    deadline = time.monotonic() + 15
    while call(cpu1, "ramStartupState", core="cpu1")["stage"] != 3:
        if time.monotonic() >= deadline:
            raise RuntimeError("CPU1 did not finish board setup and issue RAM boot")
        time.sleep(0.15)
    cpu2_state = call(cpu2, "inspect", haltedPcOnly=True)
    if cpu2_state["halted"]:
        if cpu2_state["pc"] != ENTRY["cpu2"]:
            raise RuntimeError("CPU2 stopped away from the verified RAM entry after boot")
        call(cpu2, "runAsynch")
    deadline = time.monotonic() + 90
    while True:
        other = call(cpu2, "ramStartupState", core="cpu2")
        if other["initialized"] == 1 and motor.read_var(cpu1, "flagInitializeDone") == 1:
            break
        if time.monotonic() >= deadline:
            raise RuntimeError("Both cores did not finish offset calibration and initialization")
        time.sleep(0.25)
    first = motor.read_var(cpu1, "ISRCount")
    time.sleep(0.25)
    second = motor.read_var(cpu1, "ISRCount")
    if first == second or other["isr"] == call(cpu2, "ramStartupState", core="cpu2")["isr"]:
        raise RuntimeError("Expected interrupt counters to advance on both cores")
    values = {key: motor.read_var(cpu1, key) for key in
              ("flagEnableRunAndIdentify", "faultMtrNow", "faultMtrUse", "VdcBus_V", "maxCurrent_A")}
    print(f"M1 ISR {first} -> {second}. Idle readings: {values}", flush=True)
    if any(values[key] != 0 for key in ("flagEnableRunAndIdentify", "faultMtrNow", "faultMtrUse")):
        raise RuntimeError("M1 must be stopped and fault-free before control")
    if not (0 < values["maxCurrent_A"] <= 0.30001):
        raise RuntimeError("M1 current limit is outside the prepared profile")
    # The stock server halts CPU1 on client close. The CLI verifies and resumes it;
    # this process retains the CPU2 connection until the CLI has stopped the motor.
    cpu1.close()
    subprocess.run([sys.executable, str(SCRIPTS / (motor.__name__ + ".py")), "--port", str(port),
                    "--program", str(images["cpu1"][0]), "--resume"], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["stage", "controls"])
    parser.add_argument("--port", type=int, default=4444)
    args = parser.parse_args()
    images = check_pair()
    with ExitStack() as stack:
        cpu1 = connect(stack, args.port)
        cpu2 = connect(stack, args.port + 1)
        if args.action == "stage":
            stage(cpu1, cpu2, images)
        else:
            controls(cpu1, cpu2, images, args.port)


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(str(error))
