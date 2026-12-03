#!/usr/bin/env python3
"""Bring-up step P2: power the motors and hold the arm where it is, then estop (damped), then power off.

POWERS THE MOTORS. The arm should not move on its own: the hold target is the position read before enabling.
It prints the tracking error while holding (the largest is the number to look at), then latches an estop: the
motors go to damping only (kp 0), so the arm sinks slowly under gravity, and it prints how far each joint sank.
Then it disables the motors (the arm is unpowered: support it, or start from the rest pose).

Usage: python tools/hold.py [--hold 5] [--damp 2]   (needs can0 up, see README)
"""

import argparse
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]


def run(arm, hold_s, damp_s, out=print, sleep=time.sleep, min_lift=None):
    """Hold `hold_s` s, damp `damp_s` s, disable. Returns {start, hold_max_error, sink, estop}.

    min_lift: refuse to enable unless joint2 (shoulder) reads at least this (rad): for the lifted-pose test.
    """
    dt = 1.0 / arm.hw.control_hz
    try:
        arm.start(enable=False)
        out(f"read (motors off): {np.round(arm.q, 4).tolist()}")
        if min_lift is not None and arm.q[1] < min_lift:
            raise RuntimeError(f"joint2 reads {arm.q[1]:.3f} rad, below --min-lift {min_lift}: "
                               "lift the arm first. Motors not enabled.")
        arm.enable()
        start = arm.q.copy()
        out(f"enabled, holding at {np.round(start, 4).tolist()}")
        worst = 0.0
        for i in range(max(1, int(hold_s / dt))):
            q, _ = arm.tick()
            worst = max(worst, float(np.max(np.abs(q - start))))
            if arm.estopped:
                out(f"ESTOP while holding: {arm.status()}")
                break
            if i % int(arm.hw.control_hz) == 0:
                out(f"hold {i * dt:4.1f} s  error {np.round(q - start, 4).tolist()}  {arm.status()}")
            sleep(dt)
        out(f"hold: largest error {worst:.4f} rad")
        before = arm.q.copy()
        arm.estop("hold test: estop")
        for _ in range(max(1, int(damp_s / dt))):
            arm.tick()
            sleep(dt)
        sink = arm.q - before
        out(f"estop (damped) {damp_s} s: moved {np.round(sink, 4).tolist()} rad")
        return {"start": start, "hold_max_error": worst, "sink": sink, "estop": arm.estopped}
    finally:
        arm.close()
        out("motors disabled")


def main(argv=None):
    from b601_rs_node.node import build_controller

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--hold", type=float, default=5.0, help="seconds")
    p.add_argument("--damp", type=float, default=2.0, help="seconds")
    p.add_argument("--min-lift", type=float, default=None,
                   help="refuse to enable unless joint2 reads at least this (rad)")
    a = p.parse_args(argv)
    arm, _ = build_controller({"B601_BUS": "motorbridge"})
    run(arm, a.hold, a.damp, min_lift=a.min_lift)


if __name__ == "__main__":
    main()
