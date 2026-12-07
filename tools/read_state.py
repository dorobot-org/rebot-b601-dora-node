#!/usr/bin/env python3
"""Bring-up steps P1 and P9: read the B601-RS joints (and the gripper) with the motors OFF. Never enables a motor,
never sends MIT.

RobStride motors answer a disable frame with a status frame, so this sends disable to each motor (a motor that
is off stays off) and prints, per joint: the motor's raw position, the joint angle after the hardware config's
direction and offset, the description's limits, the MOS temperature, and whether it answered.

Move each joint by hand, one at a time, in the direction the arm description calls positive, and check that
the row that changes is that joint's and that its angle goes up. At the end it prints, per joint, the range
seen, how many reads were answered, and how many answers repeated the previous one exactly (the node's
"fresh feedback" test for enabled motors relies on frames not repeating).

--gripper (P9) reads motor 7 the same way (a disable frame only) and prints a `gripper` row: its motor position
(rad) and the opening the config's open_pos / closed_pos make of it (1 open, 0 closed; not clipped, so an
uncalibrated config can read outside 0..1). Open and close the gripper by hand: the summary's motor range gives
open_pos and closed_pos.

--fk (P9, the workspace floor) also prints, for each read in which all six joints answered, a `tool` row: the tool
point (x, y, z) in metres in the base frame (+x forward, +y left, +z up), by dora-moveit's forward kinematics of the
arm description (the point arm_api's workspace box checks). Put the gripper tip on the table by hand, pointing
down: the row's z is the table's height in the base frame.

Usage: python tools/read_state.py [--seconds 30] [--rate 10] [--hw config/b601_rs.hw.yaml]
         [--description arms/b601_rs.arm.yaml] [--gripper] [--fk]
Needs can0 up at 1 Mbit/s (see README).
"""

import argparse
import math
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


TOOL = "tool"  # the summary's key (and the rows' first word) for the tool point (--fk)


def tool_point(description, hw):
    """The tool point of six joint angles (hw.motors' order): (x, y, z), metres, base frame, by dora-moveit's
    forward kinematics of the arm description. ValueError when the description's joints are not hw's, in order."""
    import numpy as np
    from dora_moveit.description.arm import load_arm_description
    from dora_moveit.description.legacy import to_robot_config
    from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics

    desc = load_arm_description(description)
    names = [j.name for j in desc.chains[0].joints]
    if names != list(hw.joints):
        raise ValueError(f"the description's joint order {names} is not the hardware config's {list(hw.joints)}")
    fk = ForwardKinematics(to_robot_config(desc))
    return lambda q: tuple(float(v) for v in fk.compute_fk(np.asarray(q, dtype=float))[0])


def run(hw, lower, upper, cycles, period, out=print, sleep=time.sleep, gripper=False, tool=None):
    """Read `cycles` times, `period` s apart. Returns {joint: {min, max, answered, repeats}}; with `gripper`
    also {"gripper": {min, max (opening), motor_min, motor_max (rad), answered, repeats}}; with `tool` (joints ->
    (x, y, z), as `tool_point` makes) also {"tool": {x, y, z: (min, max) m, points: reads with all six joints}}."""
    from b601_rs_node.bus import GRIPPER, MotorBridgeBus

    bus = MotorBridgeBus(hw, gripper=gripper)
    summary = {m.joint: {"min": math.inf, "max": -math.inf, "answered": 0, "repeats": 0} for m in hw.motors}
    if gripper:
        summary[GRIPPER] = {"min": math.inf, "max": -math.inf, "motor_min": math.inf, "motor_max": -math.inf,
                            "answered": 0, "repeats": 0}
    if tool is not None:
        summary[TOOL] = {"x": (math.inf, -math.inf), "y": (math.inf, -math.inf), "z": (math.inf, -math.inf),
                         "points": 0}
    last = {}
    bus.open()
    try:
        for cycle in range(cycles):
            bus.request_all()
            bus.poll()
            out(f"--- read {cycle + 1}/{cycles}")
            joints = {}
            for i, m in enumerate(hw.motors):
                st = bus.state(m.joint)
                s = summary[m.joint]
                if st is None or not st[3]:
                    out(f"{m.joint} id 0x{m.can_id:02X}  NO ANSWER")
                    continue
                pos, _vel, t_mos, _fresh = st
                q = m.to_joint(pos)
                joints[m.joint] = q
                s["answered"] += 1
                s["repeats"] += int(last.get(m.joint) == (pos, t_mos))
                last[m.joint] = (pos, t_mos)
                s["min"], s["max"] = min(s["min"], q), max(s["max"], q)
                flag = "" if lower[i] <= q <= upper[i] else "  OUT OF LIMITS"
                out(f"{m.joint} id 0x{m.can_id:02X}  motor {pos:+8.4f}  joint {q:+8.4f} rad "
                    f"[{lower[i]:+.3f}, {upper[i]:+.3f}]  {t_mos:5.1f} C{flag}")
            if gripper:
                _read_gripper(bus, hw.gripper, summary[GRIPPER], last, out)
            if tool is not None:
                _tool_row(tool, hw, joints, summary[TOOL], out)
            if cycle + 1 < cycles:
                sleep(period)
    finally:
        bus.close()
    out("--- summary (joint angle range seen, answered reads, exact repeats)")
    for joint, s in summary.items():
        if joint in (GRIPPER, TOOL):
            continue
        seen = f"[{s['min']:+.4f}, {s['max']:+.4f}]" if s["answered"] else "never answered"
        out(f"{joint}  {seen}  answered {s['answered']}/{cycles}  repeats {s['repeats']}")
    if gripper:
        s = summary[GRIPPER]
        seen = (f"motor [{s['motor_min']:+.4f}, {s['motor_max']:+.4f}] rad  opening [{s['min']:+.4f}, "
                f"{s['max']:+.4f}]" if s["answered"] else "never answered")
        out(f"{GRIPPER}  {seen}  answered {s['answered']}/{cycles}  repeats {s['repeats']}  "
            f"(config: open_pos {hw.gripper.open_pos:+.4f}, closed_pos {hw.gripper.closed_pos:+.4f})")
    if tool is not None:
        s = summary[TOOL]
        seen = ("  ".join(f"{k} [{s[k][0]:+.4f}, {s[k][1]:+.4f}]" for k in "xyz") + " m" if s["points"]
                else "never computed")
        out(f"{TOOL}  {seen}  FK of {s['points']}/{cycles} reads (base frame)")
    return summary


def _tool_row(tool, hw, joints, s, out):
    """One `tool` row: the tool point of this read's joint angles, or why there is none."""
    missing = [j for j in hw.joints if j not in joints]
    if missing:
        out(f"{TOOL}  no FK: {', '.join(missing)} not read")
        return
    p = tool([joints[j] for j in hw.joints])
    for k, v in zip("xyz", p):
        s[k] = (min(s[k][0], v), max(s[k][1], v))
    s["points"] += 1
    out(f"{TOOL}  x {p[0]:+.4f}  y {p[1]:+.4f}  z {p[2]:+.4f} m (base frame)")


def _read_gripper(bus, g, s, last, out):
    """One `gripper` row: motor 7's position (rad) and the opening the config makes of it."""
    from b601_rs_node.bus import GRIPPER

    st = bus.state(GRIPPER)
    if st is None or not st[3]:
        out(f"{GRIPPER} id 0x{g.can_id:02X}  NO ANSWER")
        return
    pos, _vel, t_mos, _fresh = st
    opening = g.to_opening(pos)
    s["answered"] += 1
    s["repeats"] += int(last.get(GRIPPER) == (pos, t_mos))
    last[GRIPPER] = (pos, t_mos)
    s["min"], s["max"] = min(s["min"], opening), max(s["max"], opening)
    s["motor_min"], s["motor_max"] = min(s["motor_min"], pos), max(s["motor_max"], pos)
    out(f"{GRIPPER} id 0x{g.can_id:02X}  motor {pos:+8.4f} rad  opening {opening:+8.4f}  {t_mos:5.1f} C")


def main(argv=None):
    from dora_moveit.description.arm import load_arm_description

    from b601_rs_node.hwconfig import load_hw_config

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--rate", type=float, default=10.0, help="reads per second")
    p.add_argument("--hw", type=Path, default=REPO / "config" / "b601_rs.hw.yaml")
    p.add_argument("--description", type=Path, default=REPO / "arms" / "b601_rs.arm.yaml")
    p.add_argument("--gripper", action="store_true", help="also read the gripper (motor 7), motors off (P9)")
    p.add_argument("--fk", action="store_true",
                   help="also print the tool point (x, y, z), metres, base frame, of each read (P9, the floor)")
    a = p.parse_args(argv)
    hw = load_hw_config(a.hw)
    joints = load_arm_description(a.description).chains[0].joints
    tool = tool_point(a.description, hw) if a.fk else None
    run(hw, [j.lower for j in joints], [j.upper for j in joints],
        cycles=max(1, int(a.seconds * a.rate)), period=1.0 / a.rate, gripper=a.gripper, tool=tool)


if __name__ == "__main__":
    main()
