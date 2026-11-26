"""Write the connected hand's calibration and measured joint ranges onto its own board, on its own:
the console's "Write to board" from the command line, through orca-ui (it holds the hand's port).
orca-ui's board_write operation lets the hand go of its port, orca_core's board_push writes (with
the private orca_firmware checkout), the board is read back, and the hand reconnects.

orca-ui refuses ranges that do not come from a successful measurement of this hand
(run_hand.ranges_run), and ranges on the board measured after the file's unless --replace-newer:
the operator's explicit choice to replace them.

    python -m hand_study.write_board [--replace-newer]       # with orca-ui running, the hand connected

Exits 0 when the board was written and its read-back matches what was written; otherwise it says
which: not written (and why), stopped, E-STOP, or written but read back otherwise. Nothing is
started while the hand's torque is on.
"""

from __future__ import annotations

import argparse
import sys
import time

from hand_study.hw import ApiError, call

TIMEOUT_S = 300.0
ESTOP = "stopped (e-stop)"      # the error of an operation an E-STOP ended (orca-ui's OperationManager)


class Refused(RuntimeError):
    """Nothing was started: why."""


def write(replace_newer: bool = False, timeout_s: float = TIMEOUT_S, poll_s: float = 1.0) -> dict:
    """Start orca-ui's board_write and wait for that run of it to end (its run_id): the operation as
    orca-ui ends it. Refused, starting nothing, while the hand's torque is on."""
    if call("/status").get("torque_enabled"):
        raise Refused("not written: the hand's torque is on: turn torque off first (the hand goes limp), "
                      "then write again")
    started = call("/operation/board_write/start", {"params": {"replace_newer": replace_newer}}).get("operation") or {}
    run_id = started.get("run_id")
    t0 = time.time()
    while True:
        op = call("/operation").get("operation") or {}
        if op.get("run_id") != run_id:
            return {**op, "replaced": True, "run_id": run_id}
        if op.get("state") in ("done", "error"):
            return op
        if time.time() - t0 > timeout_s:
            raise TimeoutError(f"the board write did not end in {timeout_s:.0f} s")
        time.sleep(poll_s)


def summary(op: dict) -> tuple[bool, str]:
    """(written and read back as written, one line for the operator)."""
    if op.get("replaced"):
        return False, "not written: another operation replaced the board write before it ended"
    if op.get("state") == "error":
        if op.get("error") == ESTOP:
            return False, "E-STOP: the emergency stop ended the board write before it wrote"
        return False, f"not written: the board write failed: {op.get('error') or op.get('detail')}"
    r = op.get("result")
    if r is None:
        why = op.get("detail") or "it ended without a result"
        return False, ("stopped: the board write was stopped before it wrote"
                       if str(why).startswith("stopped") else f"not written: {why}")
    if not r.get("written"):
        hint = " (--replace-newer replaces them)" if r.get("newer_on_board") else ""
        return False, f"not written: {r.get('reason')}{hint}"
    board = r.get("board") or {}
    if not r.get("confirmed"):
        return False, (f"WRITTEN, BUT THE READ-BACK DIFFERS: the board holds calibration {board.get('sequence')} "
                       f"(wrote {r.get('sequence')}) and ranges of {', '.join(board.get('ranges') or []) or 'no joint'}")
    return True, (f"written and read back: calibration {board.get('sequence')}, ranges of "
                  f"{len(board.get('ranges') or [])} joints" + (f", replacing ranges measured {r['newer_on_board']}"
                                                                if r.get("newer_on_board") else ""))


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--replace-newer", action="store_true",
                   help="replace ranges on the board measured after this computer's joint_ranges.yaml")
    a = p.parse_args()
    try:
        ok, line = summary(write(a.replace_newer))
    except (ApiError, TimeoutError, Refused) as e:
        ok, line = False, str(e)
    print(line)
    sys.exit(0 if ok else 1)
