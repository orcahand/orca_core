"""Check the Python motor API against a staged Leadshine M1 RAM session."""

import argparse
import json
import math
from pathlib import Path
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[3]))
from ti_motor import open_ram_motor


def read_motor(motor):
    return {
        **motor.get_status(),
        "position_deg": motor.get_position("degrees"),
        "encoder_count": motor.get_position("counts"),
        "velocity_hz": motor.get_velocity(),
        "velocity_target_hz": motor.get_velocity_target(),
        "current_limit_a": motor.get_current_limit(),
    }


def check_motor(motor, pulse):
    before = read_motor(motor)
    print("Before test", json.dumps(before), flush=True)
    if not before["flagInitializeDone"] or any(before[key] for key in (
        "flagEnableRunAndIdentify", "flagRunIdentAndOnLine", "faultMtrNow", "faultMtrUse"
    )):
        raise RuntimeError("Expected initialized, stopped, fault-free M1")
    if not 21.6 <= before["VdcBus_V"] <= 26.4:
        raise RuntimeError("Unexpected bus voltage for this 24 V bench")
    if motor.get("ISRCount") == before["ISRCount"]:
        raise RuntimeError("M1 interrupt counter did not advance")

    motor.set_velocity(15.0)
    motor.set_current_limit(0.3)
    if motor.get_velocity_target() != 15.0 or not math.isclose(
        motor.get_current_limit(), 0.3, abs_tol=1e-6
    ):
        raise RuntimeError("Speed or current limit readback did not match")
    print("Readback confirmed 15 Hz and 0.3 A.", flush=True)

    if pulse:
        print("M1 pulse in 10 seconds.", flush=True)
        time.sleep(10)
        print("Requesting a 0.30-second run.", flush=True)
        try:
            motor.start()
            time.sleep(0.30)
        finally:
            motor.stop()
        time.sleep(0.15)

    after = read_motor(motor)
    print("After test", json.dumps(after), flush=True)
    if any(after[key] for key in (
        "flagEnableRunAndIdentify", "flagRunIdentAndOnLine", "faultMtrNow", "faultMtrUse"
    )):
        raise RuntimeError("Final state was not stopped and fault-free")
    print(f"Encoder {before['encoder_count']} -> {after['encoder_count']}", flush=True)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog="In motor_control.bat, choose 2 (Boot RAM), wait for staging to pass, "
               "and leave the launcher open while running this script.",
    )
    parser.add_argument("--port", type=int, default=4444)
    parser.add_argument("--pulse", action="store_true", help="Request a brief M1 run after verified readback")
    args = parser.parse_args()
    try:
        with open_ram_motor(port=args.port, restore_settings=True) as motor:
            check_motor(motor, args.pulse)
    except ConnectionRefusedError:
        raise SystemExit(
            f"TI DSS connection refused on the configured port pair {args.port}/{args.port + 1}.\n"
            "Open motor_control.bat and choose 2 (Boot RAM). Wait for RAM staging to pass, "
            "leave the launcher open at its menu, then rerun this script.\n"
            "If you changed the base port in settings.json, pass the same value with --port."
        ) from None


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError) as error:
        raise SystemExit(f"{error}\nIf the motor supply is on, switch it off at the bench.") from None
