#!/usr/bin/env python3
"""Bring-up step P1: read the B601-RS joints with the motors OFF. Never enables a motor, never sends MIT.

RobStride motors answer a disable frame with a status frame, so this sends disable to each motor (a motor that
is off stays off) and prints, per joint: the motor's raw position, the joint angle after the hardware config's
direction and offset, the description's limits, the MOS temperature, and whether it answered.

Move each joint by hand, one at a time, in the direction the arm description calls positive, and check that
the row that changes is that joint's and that its angle goes up. At the end it prints, per joint, the range
seen, how many reads were answered, and how many answers repeated the previous one exactly (the node's
"fresh feedback" test for enabled motors relies on frames not repeating).

Usage: python tools/read_state.py [--seconds 30] [--rate 10] [--hw config/b601_rs.hw.yaml]
         [--description arms/b601_rs.arm.yaml]
Needs can0 up at 1 Mbit/s (see README).
"""

import argparse
import math
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]


def run(hw, lower, upper, cycles, period, out=print, sleep=time.sleep):
    """Read `cycles` times, `period` s apart. Returns {joint: {min, max, answered, repeats}}."""
    from b601_rs_node.bus import MotorBridgeBus

    bus = MotorBridgeBus(hw)
    summary = {m.joint: {"min": math.inf, "max": -math.inf, "answered": 0, "repeats": 0} for m in hw.motors}
    last = {}
    bus.open()
    try:
        for cycle in range(cycles):
            bus.request_all()
            bus.poll()
            out(f"--- read {cycle + 1}/{cycles}")
            for i, m in enumerate(hw.motors):
                st = bus.state(m.joint)
                s = summary[m.joint]
                if st is None or not st[3]:
                    out(f"{m.joint} id 0x{m.can_id:02X}  NO ANSWER")
                    continue
                pos, _vel, t_mos, _fresh = st
                q = m.to_joint(pos)
                s["answered"] += 1
                s["repeats"] += int(last.get(m.joint) == (pos, t_mos))
                last[m.joint] = (pos, t_mos)
                s["min"], s["max"] = min(s["min"], q), max(s["max"], q)
                flag = "" if lower[i] <= q <= upper[i] else "  OUT OF LIMITS"
                out(f"{m.joint} id 0x{m.can_id:02X}  motor {pos:+8.4f}  joint {q:+8.4f} rad "
                    f"[{lower[i]:+.3f}, {upper[i]:+.3f}]  {t_mos:5.1f} C{flag}")
            if cycle + 1 < cycles:
                sleep(period)
    finally:
        bus.close()
    out("--- summary (joint angle range seen, answered reads, exact repeats)")
    for joint, s in summary.items():
        seen = f"[{s['min']:+.4f}, {s['max']:+.4f}]" if s["answered"] else "never answered"
        out(f"{joint}  {seen}  answered {s['answered']}/{cycles}  repeats {s['repeats']}")
    return summary


def main(argv=None):
    from dora_moveit.description.arm import load_arm_description

    from b601_rs_node.hwconfig import load_hw_config

    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--seconds", type=float, default=30.0)
    p.add_argument("--rate", type=float, default=10.0, help="reads per second")
    p.add_argument("--hw", type=Path, default=REPO / "config" / "b601_rs.hw.yaml")
    p.add_argument("--description", type=Path, default=REPO / "arms" / "b601_rs.arm.yaml")
    a = p.parse_args(argv)
    hw = load_hw_config(a.hw)
    joints = load_arm_description(a.description).chains[0].joints
    run(hw, [j.lower for j in joints], [j.upper for j in joints],
        cycles=max(1, int(a.seconds * a.rate)), period=1.0 / a.rate)


if __name__ == "__main__":
    main()
