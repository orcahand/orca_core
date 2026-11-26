"""Write the connected hand's calibration and measured joint ranges onto its own board, on its own:
the console's "Write to board" from the command line, through orca-ui (it holds the hand's port).
orca-ui's board_write operation lets the hand go of its port, orca_core's board_push writes (with
the private orca_firmware checkout), the board is read back, and the hand reconnects.

orca-ui refuses ranges that do not come from a successful measurement of this hand
(run_hand.ranges_run), and ranges on the board measured after the file's unless --replace-newer:
the operator's explicit choice to replace them.

    python -m hand_study.write_board [--replace-newer]       # with orca-ui running, the hand connected

Exits 0 when the board was written and its read-back matches what was written.
"""

from __future__ import annotations

import argparse
import sys
import time

from hand_study.hw import ApiError, call

TIMEOUT_S = 300.0


def write(replace_newer: bool = False, timeout_s: float = TIMEOUT_S, poll_s: float = 1.0) -> dict:
    """Start orca-ui's board_write and wait for it to end: the operation as orca-ui ends it."""
    call("/operation/board_write/start", {"params": {"replace_newer": replace_newer}})
    t0 = time.time()
    while True:
        op = call("/operation").get("operation") or {}
        if op.get("kind") == "board_write" and op.get("state") in ("done", "error", "stopped"):
            return op
        if time.time() - t0 > timeout_s:
            raise TimeoutError(f"the board write did not end in {timeout_s:.0f} s")
        time.sleep(poll_s)


def summary(op: dict) -> tuple[bool, str]:
    """(written and read back as written, one line for the operator)."""
    if op.get("state") != "done":
        return False, f"the board write ended {op.get('state')}: {op.get('error') or op.get('detail')}"
    r = op.get("result") or {}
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
    except (ApiError, TimeoutError) as e:
        ok, line = False, str(e)
    print(line)
    sys.exit(0 if ok else 1)
