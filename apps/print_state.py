#!/usr/bin/env python3
"""Prints what the arm node reports (bring-up P5, the manifest's b601_rs_read flow): the measured joints from
``arm_joint_state`` and ``enabled`` / ``estop`` / ``fault`` from ``arm_status``, one line every PRINT_PERIOD_S."""

import time

PRINT_PERIOD_S = 0.5


def line(state, status) -> str:
    """One line: every joint of every chain (rad), then the status (``None``: none received yet)."""
    joints = " ".join(f"{n}={q:+.4f}" for ch in state.chains.values() for n, q in zip(ch.names, ch.position))
    if status is None:
        return f"[print_state] {joints} | status: none yet"
    estop = status.estop and (status.estop.reason, status.estop.state)
    return f"[print_state] {joints} | enabled={status.enabled} estop={estop} fault={status.fault}"


def main():  # pragma: no cover - needs the dora runtime
    from dora import Node

    from dora_moveit.controller.messages import decode_state, decode_status

    state = status = None
    last = 0.0
    for event in Node():
        if event["type"] != "INPUT":
            continue
        if event["id"] == "arm_joint_state":
            state = decode_state(event["value"])
        elif event["id"] == "arm_status":
            status = decode_status(event["value"])
        if state is not None and time.monotonic() - last >= PRINT_PERIOD_S:
            print(line(state, status), flush=True)
            last = time.monotonic()


if __name__ == "__main__":
    main()
