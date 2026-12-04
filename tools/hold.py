#!/usr/bin/env python3
"""Bring-up step P2: power the motors and hold the arm where it is, then damp, then power off.

POWERS THE MOTORS. The arm should not move on its own: the hold target is the position read before enabling.
It prints the tracking error while holding (the largest is the number to look at); a hardware fault (link lost,
over temperature, tracking error) ends the hold. Then the motors get damping only (kp 0), so the arm sinks slowly
under gravity, and it prints how far each joint sank. On exit it keeps damping until the arm is still (at most
8 s), then disables the motors only if joints 2 and 3 rest on their stops (no powered lowering here); a lifted arm
(still or sinking) is left damping (kp 0): support the arm, lower it onto its stops, cut the 48 V.

Usage: python tools/hold.py [--hold 5] [--damp 2]   (needs can0 up, see README)
"""

import argparse
import time
from pathlib import Path

import numpy as np

from b601_rs_node.controller import EXIT_LINES

REPO = Path(__file__).resolve().parents[1]


READ_PERIOD = 0.2  # s between reads while waiting for the lift
STEADY_S = 2.0  # the lifted arm must hold still (every joint within STEADY_TOL) this long before enabling
STEADY_TOL = 0.02


def _wait_for_lift(arm, min_lift, wait_s, out, sleep):
    """Read (motors off) until joint2 >= min_lift and the arm is steady for STEADY_S; at most wait_s."""
    needed = int(round(STEADY_S / READ_PERIOD)) + 1  # reads spanning STEADY_S
    steady, ref = 0, None
    for i in range(int(wait_s / READ_PERIOD)):
        sleep(READ_PERIOD)
        arm.read(arm.clock())  # motors off: reads only
        if arm.q[1] < min_lift:
            steady, ref = 0, None
        elif ref is None or np.max(np.abs(arm.q - ref)) > STEADY_TOL:
            steady, ref = 1, arm.q.copy()
        else:
            steady += 1
        if i % 5 == 0:
            out(f"waiting for the lift: joint2 {arm.q[1]:+.3f} (need {min_lift}), steady {steady}/{needed}")
        if steady >= needed:
            return
    raise RuntimeError(f"arm not lifted and steady within {wait_s} s (joint2 {arm.q[1]:.3f}). Motors not enabled.")


def run(arm, hold_s, damp_s, out=print, sleep=time.sleep, min_lift=None, wait_lift=None):
    """Hold `hold_s` s, damp `damp_s` s, disable. Returns {start, hold_max_error, sink, fault}.

    min_lift: refuse to enable unless joint2 (shoulder) reads at least this (rad): for the lifted-pose test.
    wait_lift: with min_lift, wait up to this many seconds (motors off) for the arm to be lifted and steady.
    """
    dt = 1.0 / arm.hw.control_hz
    try:
        arm.start(enable=False)
        out(f"read (motors off): {np.round(arm.q, 4).tolist()}")
        if min_lift is not None and wait_lift:
            _wait_for_lift(arm, min_lift, wait_lift, out, sleep)
        if min_lift is not None and arm.q[1] < min_lift:
            raise RuntimeError(f"joint2 reads {arm.q[1]:.3f} rad, below --min-lift {min_lift}: "
                               "lift the arm first. Motors not enabled.")
        arm.enable()
        arm.start_feedforward()  # the node waits for the first motion; this tool holds (a lifted arm) right away
        start = arm.q.copy()
        out(f"enabled, holding at {np.round(start, 4).tolist()}")
        worst, fault = 0.0, None
        for i in range(max(1, int(hold_s / dt))):
            fault = arm.read(arm.clock())
            q = arm.q.copy()
            worst = max(worst, float(np.max(np.abs(q - start))))
            if fault:
                out(f"FAULT while holding: {fault} ({arm.fault_detail})")
                break
            arm.drive("hold", start, arm.clock())
            if i % int(arm.hw.control_hz) == 0:
                out(f"hold {i * dt:4.1f} s  error {np.round(q - start, 4).tolist()}  "
                    f"max temp {np.max(arm.temps):.1f} C")
            sleep(dt)
        out(f"hold: largest error {worst:.4f} rad")
        before = arm.q.copy()
        for _ in range(max(1, int(damp_s / dt))):
            arm.drive("damp", None, arm.clock())
            sleep(dt)
            arm.read(arm.clock())
        sink = arm.q - before
        out(f"damped {damp_s} s: moved {np.round(sink, 4).tolist()} rad")
        return {"start": start, "hold_max_error": worst, "sink": sink, "fault": fault}
    finally:
        out(EXIT_LINES[arm.close()][0])  # damps until still (at most 8 s), disables only at rest; else leaves damping


def main(argv=None):
    from b601_rs_node.node import build_controller

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--hold", type=float, default=5.0, help="seconds")
    p.add_argument("--damp", type=float, default=2.0, help="seconds")
    p.add_argument("--min-lift", type=float, default=None,
                   help="refuse to enable unless joint2 reads at least this (rad)")
    p.add_argument("--wait-lift", type=float, default=None,
                   help="with --min-lift: wait up to this many seconds (motors off) for a steady lift")
    p.add_argument("--delay", type=float, default=0.0, help="seconds to wait before anything else")
    a = p.parse_args(argv)
    time.sleep(a.delay)
    arm, _ = build_controller({"B601_BUS": "motorbridge"})
    run(arm, a.hold, a.damp, min_lift=a.min_lift, wait_lift=a.wait_lift)


if __name__ == "__main__":
    main()
