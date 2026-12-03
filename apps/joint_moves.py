#!/usr/bin/env python3
"""Joint moves through dora-moveit's MoveGroup: home, a few targets, home. Prints the arrival error of each.

APP_SCALE (default 1.0) scales every target toward home: the real arm starts with a small scale.
A target counts as reached only when the measured joints are within ARRIVAL_TOLERANCE of it: dora-moveit's
executor reports a trajectory complete when its interpolation ends, whether the arm moved or not.
"""

import os
import time

import numpy as np

from dora_moveit.workflow.move_group import MoveGroup

ARRIVAL_TOLERANCE = 0.02  # rad, largest joint error (APP_ARRIVAL_TOLERANCE overrides it)

TARGETS = {
    "a": [0.4, 0.4, 0.5, 0.0, 0.0, 0.0],
    "b": [-0.4, 0.6, 0.9, 0.3, -0.3, 0.5],
    "c": [0.0, 0.8, 1.2, -0.3, 0.3, -0.5],
}


def tolerance(env=os.environ) -> float:
    return float(env.get("APP_ARRIVAL_TOLERANCE", ARRIVAL_TOLERANCE))


def arrival(go_ok, measured, goal, tol=ARRIVAL_TOLERANCE):
    """(reached, largest joint error): reached = the go succeeded and the arm is measured within tol of the goal."""
    err = float(np.max(np.abs(np.asarray(measured, dtype=float) - np.asarray(goal, dtype=float))))
    return bool(go_ok and err <= tol), err


def main():
    scale = float(os.environ.get("APP_SCALE", "1.0"))
    tol = tolerance()
    group = MoveGroup("b601_rs")
    home = np.zeros(6)
    results = []
    for name, goal in [("home", home)] + [(k, home + scale * (np.array(v) - home)) for k, v in TARGETS.items()] + [
            ("home", home)]:
        ok = group.go(list(goal), wait=True, timeout=60.0)
        time.sleep(0.5)
        q = np.array(group.get_current_joint_values())
        reached, err = arrival(ok, q, goal, tol)
        results.append((name, reached, err))
        status = "reached" if reached else ("NOT REACHED" if ok else "FAILED (go)")
        print(f"[joint_moves] {name}: {status}, max joint error {err:.4f} rad, "
              f"error per joint {np.round(q - goal, 3).tolist()}", flush=True)
    print(f"[joint_moves] done: {sum(ok for _, ok, _ in results)}/{len(results)} reached, "
          f"worst error {max(e for _, _, e in results):.4f} rad", flush=True)
    group.shutdown()


if __name__ == "__main__":
    main()
