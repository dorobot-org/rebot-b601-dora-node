#!/usr/bin/env python3
"""Build the MuJoCo model of the B601-RS from the vendor URDF: build/b601_rs.xml.

Usage: python tools/build_sim.py <reBotArm_control_py>/urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf

The model has the six arm joints first (qpos[0:6], one position actuator each, so the arm description's
defaults hold: no simulation layout fields), the two gripper fingers after them without actuators, a floor,
and a keyframe at the description's home pose. The meshes stay in the vendor checkout.
"""

import sys
from pathlib import Path

import mujoco

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
KP = (200.0, 300.0, 300.0, 80.0, 60.0, 40.0)


def _spec(urdf: Path) -> "mujoco.MjSpec":
    # URDF mesh paths are relative to the package root (one level up from urdf/). Keep fixed-joint bodies
    # (gripper_end is the tool frame) instead of fusing them into their parents.
    spec = mujoco.MjSpec.from_string(urdf.read_text())
    spec.meshdir = str(urdf.resolve().parents[1])
    spec.compiler.discardvisual = False
    spec.compiler.fusestatic = False
    return spec


def compile_urdf(urdf: Path) -> "mujoco.MjModel":
    """The arm alone, as compiled from the URDF (for kinematics checks)."""
    return _spec(urdf).compile()


def build(urdf: Path) -> str:
    spec = _spec(urdf)
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1], pos=[0, 0, 0],
                            rgba=[0.8, 0.8, 0.8, 1])
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1])
    for name, kp in zip(ARM_JOINTS, KP):
        j = spec.joint(name)
        j.damping = 2.0
        act = spec.add_actuator(name=f"act_{name}", target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=kp)
        act.ctrlrange = j.range
        act.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
    model = spec.compile()
    key = spec.add_key(name="home", qpos=[0.0] * model.nq, ctrl=[0.0] * model.nu)
    spec.compile()
    return spec.to_xml()


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if len(argv) != 1:
        raise SystemExit(__doc__.split("\n\n")[1])
    out = Path(__file__).resolve().parents[1] / "build" / "b601_rs.xml"
    out.parent.mkdir(exist_ok=True)
    out.write_text(build(Path(argv[0])))
    print(f"wrote {out}")


if __name__ == "__main__":
    main()
