"""Inspect CPU1 and optionally read motor values using verified firmware symbols."""

import argparse
import importlib.util
import json
from pathlib import Path
import time

from DSSClient import DSSClient


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=4444)
    parser.add_argument("--program", type=Path, help="Matching CPU1 .out with debug symbols; verification only")
    args = parser.parse_args()
    client = DSSClient(args.host, args.port)
    client.open()
    try:
        response = client.execute({"name": "connect"})
        if response.get("status") != "OK" and "already connected" not in response.get("message", "").lower():
            raise RuntimeError(response.get("message", response))
        state = client.execute({"name": "inspect"})
        if state.get("status") != "OK":
            raise RuntimeError(state.get("message", state))
        print(json.dumps(state, indent=2))
        if not args.program:
            print("Connection inspected. Motor telemetry needs a matching --program file.")
            return
        spec = importlib.util.spec_from_file_location(
            "ti_memory_cli", Path(__file__).with_name("omegasuperultimateamazingsuperbextraviganttests.py")
        )
        cli = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cli)
        cli.verify_firmware(client, args.program)
        keys = ("flagInitializeDone", "VdcBus_V", "ISRCount", "faultMtrNow",
                "faultMtrUse", "flagEnableRunAndIdentify", "speedRef_Hz", "speed_Hz")
        for sample in range(2):
            print(json.dumps({key: cli.read_var(client, key) for key in keys}, indent=2))
            if sample == 0:
                time.sleep(0.25)
    finally:
        client.close()


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError) as error:
        raise SystemExit(str(error))
