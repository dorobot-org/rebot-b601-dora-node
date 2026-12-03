#!/usr/bin/env python3
"""Joint moves through dora-moveit's MoveGroup: home, a few targets, home. Prints the arrival error of each.

MoveGroup reads the arm's ``arm_joint_state`` and ``gate_status`` and sends ``stop_request``, ``estop_request``,
``release_request`` to the safety gate (arm controller contract v1). The executor reports a motion succeeded only
after measured arrival within its ``ARRIVAL_TOLERANCE``; this app judges the arrival once more from the measured
joints, against ARRIVAL_TOLERANCE here (APP_ARRIVAL_TOLERANCE overrides it).

APP_SCALE (default 1.0) scales every target toward home: the real arm starts with a small scale.
APP_PROBE=1 (off by default) adds a stop / estop / release probe after the moves: a motion toward the first target
is stopped mid-way (stop() must be True), then estop(): a go() must fail and the arm must not move; release() must
be True and a go() after it must succeed; then home. It prints one "[joint_moves] probe:" line.

The probe releases only its own estop. It runs only when all five moves reached their targets and the gate is not
latched, and it sends the release only when the gate is latched by the probe's estop alone: the gate's
``latch_reason`` is ``app_probe`` (an estop request overwrites it), the adapter's estop reason is ``app_probe``
too (the adapter keeps its first reason, so a hardware fault that latched first shows there) and the adapter
reports no fault. Otherwise it prints "probe: ABORTED (...)" and leaves the arm latched: a hardware-fault latch
(damping) is the operator's to release.
"""

import os
from pathlib import Path
from typing import Optional

import numpy as np

ARRIVAL_TOLERANCE = 0.02  # rad, largest joint error (APP_ARRIVAL_TOLERANCE overrides it)
PROBE_STILL = 0.005  # rad: the arm counts as not moved while estopped when no joint moved more than this
PROBE_REASON = "app_probe"  # the probe's estop reason
MOVES = 5  # home, a, b, c, home

TARGETS = {
    "a": [0.4, 0.4, 0.5, 0.0, 0.0, 0.0],
    "b": [-0.4, 0.6, 0.9, 0.3, -0.3, 0.5],
    "c": [0.0, 0.8, 1.2, -0.3, 0.3, -0.5],
}


def tolerance(env=os.environ) -> float:
    return float(env.get("APP_ARRIVAL_TOLERANCE", ARRIVAL_TOLERANCE))


def probe_enabled(env=os.environ) -> bool:
    return env.get("APP_PROBE", "0") == "1"


def chain_name(env=os.environ) -> str:
    """The description's chain (MoveGroup's group name; an unknown name would silently mean the first chain)."""
    from dora_moveit.description.arm import load_arm_description

    return load_arm_description(Path(env["ROBOT_DESCRIPTION"])).chains[0].name


def arrival(go_ok, measured, goal, tol=ARRIVAL_TOLERANCE):
    """(reached, largest joint error): reached = the go succeeded and the arm is measured within tol of the goal."""
    err = float(np.max(np.abs(np.asarray(measured, dtype=float) - np.asarray(goal, dtype=float))))
    return bool(go_ok and err <= tol), err


def _moved(group, q0) -> float:
    return float(np.max(np.abs(np.array(group.get_current_joint_values()) - q0)))


def probe_blocker(results, gate_status) -> Optional[str]:
    """Why the probe must not run (None: it may): not all five moves reached, or the gate latched (or unknown)."""
    missed = [name for name, reached, _ in results if not reached]
    if len(results) != MOVES or missed:
        return f"{len(results) - len(missed)}/{MOVES} moves reached" + (f", not {', '.join(missed)}" if missed else "")
    return latch_blocker(gate_status)


def latch_blocker(gate_status) -> Optional[str]:
    """None when the gate is known to be not latched; else why not."""
    if not gate_status:
        return "no gate_status received"
    if gate_status.get("latched") is not False:
        return f"the gate is latched by {gate_status.get('latch_reason')}"
    return None


def release_blocker(gate_status, reason: str = PROBE_REASON) -> Optional[str]:
    """Why the probe must not release (None: it may): the gate must be latched by the probe's estop alone."""
    if not gate_status:
        return "no gate_status received"
    if gate_status.get("latched") is not True:
        return "the gate is not latched"
    if gate_status.get("latch_reason") != reason:
        return f"latched by {gate_status.get('latch_reason')}"
    adapter = gate_status.get("adapter")
    if not isinstance(adapter, dict):
        return "no arm_status from the adapter"
    estop = adapter.get("estop") or {}
    if estop.get("reason") != reason:
        return f"latched by {estop.get('reason')}" if estop else "the adapter reports no estop"
    if adapter.get("fault") is not None:
        return f"adapter fault {adapter['fault']}"
    return None


def _adapter_estop(group) -> bool:
    return bool(((group._gate_status or {}).get("adapter") or {}).get("estop"))


def stop_probe(group, goal) -> dict:
    """Stop, estop and release during a real motion (see the module doc). Uses MoveGroup's event pump
    (``_poll_until``) and its last ``gate_status`` (``_gate_status``) to see the estop latch. ``aborted``: why
    it stopped early, the arm left latched (None: it ran to the end)."""
    pump = group._poll_until
    result = {"stop": None, "go_while_estopped": None, "moved_while_estopped": 0.0, "moved_before_stop": 0.0,
              "release": False, "go_after_release": False, "aborted": None}
    result["aborted"] = latch_blocker(group._gate_status)
    if result["aborted"]:
        return result
    q0 = np.array(group.get_current_joint_values())
    group.go(list(goal), wait=False)
    pump(lambda: _moved(group, q0) > 0.02, timeout=15.0)  # under way
    pump(lambda: False, timeout=0.3)
    result["moved_before_stop"] = _moved(group, q0)
    result["stop"] = group.stop()

    group.estop(PROBE_REASON)
    pump(lambda: (group._gate_status or {}).get("latched") is True, timeout=2.0)
    q_estop = np.array(group.get_current_joint_values())
    result["go_while_estopped"] = group.go(list(goal), wait=True, timeout=10.0)
    pump(lambda: False, timeout=1.0)
    result["moved_while_estopped"] = _moved(group, q_estop)

    pump(lambda: _adapter_estop(group), timeout=2.0)  # the adapter's report of the latch
    blocker = release_blocker(group._gate_status)
    if blocker is not None:
        result["aborted"] = blocker
        return result
    result["release"] = group.release()
    result["go_after_release"] = group.go(list(goal), wait=True)
    return result


def probe_ok(result: dict) -> bool:
    return (not result.get("aborted") and result["stop"] is True and result["go_while_estopped"] is False
            and result["moved_while_estopped"] <= PROBE_STILL and result["release"] is True
            and result["go_after_release"] is True)


def main():
    from dora_moveit.workflow.move_group import MoveGroup

    scale = float(os.environ.get("APP_SCALE", "1.0"))
    tol = tolerance()
    group = MoveGroup(chain_name())
    home = np.zeros(6)
    goals = [("home", home)] + [(k, home + scale * (np.array(v) - home)) for k, v in TARGETS.items()] + [
        ("home", home)]
    results = []
    for name, goal in goals:
        ok = group.go(list(goal), wait=True, timeout=60.0)
        group._poll_until(lambda: False, timeout=0.5)  # settle 0.5 s, reading arm_joint_state all along
        q = np.array(group.get_current_joint_values())
        reached, err = arrival(ok, q, goal, tol)
        results.append((name, reached, err))
        status = "reached" if reached else ("NOT REACHED" if ok else "FAILED (go)")
        print(f"[joint_moves] {name}: {status}, max joint error {err:.4f} rad, "
              f"error per joint {np.round(q - goal, 3).tolist()}", flush=True)
    print(f"[joint_moves] done: {sum(ok for _, ok, _ in results)}/{len(results)} reached, "
          f"worst error {max(e for _, _, e in results):.4f} rad", flush=True)
    if probe_enabled():
        blocker = probe_blocker(results, group._gate_status)
        if blocker is not None:
            print(f"[joint_moves] probe: NOT RUN ({blocker})", flush=True)
            group.shutdown()
            return
        result = stop_probe(group, goals[1][1])
        if result["aborted"]:
            print(f"[joint_moves] probe: ABORTED ({result['aborted']}): no release sent, the arm stays latched; "
                  "a hardware fault is the operator's to release", flush=True)
            group.shutdown()
            return
        print(f"[joint_moves] probe: {'PASS' if probe_ok(result) else 'FAIL'}: stop {result['stop']}, "
              f"go while estopped {result['go_while_estopped']} (moved {result['moved_while_estopped']:.4f} rad), "
              f"release {result['release']}, go after release {result['go_after_release']} "
              f"(stopped after {result['moved_before_stop']:.3f} rad)", flush=True)
        home_ok = group.go(list(home), wait=True, timeout=60.0)
        print(f"[joint_moves] probe: back home {home_ok}", flush=True)
    group.shutdown()


if __name__ == "__main__":
    main()
