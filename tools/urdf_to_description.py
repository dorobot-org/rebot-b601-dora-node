#!/usr/bin/env python3
"""Write arms/b601_rs.arm.yaml (dora-moveit arm description 1.0) from the vendor URDF.

Usage: python tools/urdf_to_description.py <reBotArm_control_py>/urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf

Sources of every number:
- joint origins, axes, effort: the URDF (reBotArm_control_py, urdf/00-arm-rs_asm-v3).
- position limits: the URDF's, narrowed to the Seeed LeRobot plugin's soft limits for the RS
  (lerobot-robot-seeed-b601 1.0.1, SeeedB601RSFollowerConfig.joint_limits), whichever is tighter.
  UNVERIFIED: assumes the plugin's action convention equals the URDF's joint convention; checked on the
  arm in bring-up step P1.
- velocity: conservative operating limits chosen here, not the motors' maxima (the URDF says 40-50 rad/s).
- tool: the fixed joint to gripper_end (translation only; the core's EE_OFFSET is a translation).
- named poses: home is the zero pose (the arm folded, the tool level and pointing forward); joints 2 and 3 sit
  on their lower limits there, so a relative move down or back from home has no solution. ready is home moved
  4 cm forward and 8 cm up with the tool still level (joint4 = joint2 - joint3), found on the fake arm through
  arm_api: from it a 5 cm move in every base-frame direction is reachable. UNVERIFIED on the real arm.
- collision: placeholder spheres (base, then one per link). dora-moveit's planner does not yet use
  LINK_TRANSFORMS for collision (SimpleFK), so these do not protect the arm yet.
"""

import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
TOOL_JOINT = "j_gripper_end"
# Seeed plugin soft limits in degrees, in joint order (shoulder_pan .. wrist_roll).
VENDOR_LIMITS_DEG = ((-145.0, 145.0), (0.0, 170.0), (0.0, 200.0), (-80.0, 90.0), (-90.0, 90.0), (-130.0, 130.0))
VELOCITY = (1.0, 1.0, 1.0, 1.5, 1.5, 1.5)  # rad/s
READY = [0.0, 0.52, 0.36, 0.16, 0.0, 0.0]  # rad, see "named poses" above
COLLISION_RADII = (0.06, 0.05, 0.05, 0.045, 0.04, 0.035, 0.035)  # base, link1..link6 (m)

HEADER = (
    "# reBot Arm B601-RS (RobStride motors), dora-moveit arm description 1.0.\n"
    "# Written by tools/urdf_to_description.py from the vendor URDF; see that file for the source of each number.\n"
    "# Joint limits and directions are UNVERIFIED on the arm until bring-up step P1.\n"
)


def _vec(text):
    return [float(v) for v in text.split()]


def urdf_joints(urdf: Path):
    root = ET.parse(urdf).getroot()
    by_name = {j.get("name"): j for j in root.findall("joint")}
    out = []
    for name in ARM_JOINTS:
        j = by_name[name]
        o, a, lim = j.find("origin"), j.find("axis"), j.find("limit")
        out.append({
            "name": name,
            "xyz": _vec(o.get("xyz")), "rpy": _vec(o.get("rpy")), "axis": _vec(a.get("xyz")),
            "lower": float(lim.get("lower")), "upper": float(lim.get("upper")), "effort": float(lim.get("effort")),
        })
    return out


def tool_xyz(urdf: Path):
    root = ET.parse(urdf).getroot()
    j = next(j for j in root.findall("joint") if j.get("name") == TOOL_JOINT)
    return _vec(j.find("origin").get("xyz"))


def _inward(value: float, lower_bound: bool) -> float:
    """Round to 4 decimals towards the inside of the range."""
    scaled = value * 1e4
    return float((np.ceil(scaled) if lower_bound else np.floor(scaled)) / 1e4)


def description_from_urdf(urdf: Path) -> dict:
    joints = []
    for u, (lo_deg, hi_deg), vel in zip(urdf_joints(urdf), VENDOR_LIMITS_DEG, VELOCITY):
        joints.append({
            "name": u["name"],
            "type": "revolute",
            "lower": _inward(max(u["lower"], np.radians(lo_deg)), True),
            "upper": _inward(min(u["upper"], np.radians(hi_deg)), False),
            "velocity": vel,
            "effort": u["effort"],
            "axis": u["axis"],
            "origin": {"xyz": u["xyz"], "rpy": u["rpy"]},
        })
    return {
        "format": "arm_description",
        "version": "1.0",
        "name": "b601_rs",
        "collision_margin": 0.02,
        "chains": {"main": {
            "mount": {"parent": "world", "xyz": [0.0, 0.0, 0.0], "rpy": [0.0, 0.0, 0.0]},
            "joints": joints,
            "collision": [{"link": "base" if i == 0 else f"link{i}", "shape": "sphere", "size": [r]}
                          for i, r in enumerate(COLLISION_RADII)],
            "tool": {"xyz": tool_xyz(urdf)},
            "named_poses": {"home": [0.0] * 6, "ready": list(READY)},
        }},
    }


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if len(argv) != 1:
        raise SystemExit(__doc__.split("\n\n")[1])
    data = description_from_urdf(Path(argv[0]))
    from dora_moveit.description.arm import parse_arm_description

    parse_arm_description(data, "generated")  # validate before writing
    out = Path(__file__).resolve().parents[1] / "arms" / "b601_rs.arm.yaml"
    out.write_text(HEADER + yaml.safe_dump(data, sort_keys=False, width=120))
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
