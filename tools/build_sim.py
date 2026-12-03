#!/usr/bin/env python3
"""Build the MuJoCo model of the B601-RS from the vendor URDF: build/b601_rs.xml.

Usage: python tools/build_sim.py <reBotArm_control_py>/urdf/00-arm-rs_asm-v3/urdf/00-arm-rs_asm-v3.urdf

The model has no self-collision (the arm collides with the floor only), the six arm joints first (qpos[0:6], one position actuator each, so the arm description's
defaults hold: no simulation layout fields), the two gripper fingers after them without actuators, a floor,
and a keyframe at the description's home pose. The meshes stay in the vendor checkout.
"""

import sys
from pathlib import Path

import mujoco

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
KP = (1000.0, 1500.0, 1500.0, 400.0, 300.0, 200.0)  # stiff: the simulated arm settles within the app's 0.02 rad
ARMATURE = 0.02  # reflected rotor inertia (kg m^2), also keeps the stiff wrist actuators stable at MuJoCo's 2 ms step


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
    # No self-collision: the convex hulls of neighbouring link meshes overlap (base_link and link1 by 1 cm
    # at home, and base_link is welded to the world, so MuJoCo's parent-child filter does not apply). Arm
    # geoms (contype 1, conaffinity 2) collide only with the floor (contype 2, conaffinity 1).
    for geom in spec.geoms:
        geom.contype, geom.conaffinity = 1, 2
    spec.worldbody.add_geom(name="floor", type=mujoco.mjtGeom.mjGEOM_PLANE, size=[1, 1, 0.1], pos=[0, 0, 0],
                            rgba=[0.8, 0.8, 0.8, 1], contype=2, conaffinity=1)
    spec.worldbody.add_light(pos=[0, 0, 2], dir=[0, 0, -1])
    for name, kp in zip(ARM_JOINTS, KP):
        j = spec.joint(name)
        j.damping = [2.0, 0.0, 0.0]  # MuJoCo 4: polynomial coefficients; dora-mujoco overrides it anyway
        j.armature = ARMATURE
        act = spec.add_actuator(name=f"act_{name}", target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=kp)
        act.ctrlrange = j.range
        act.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE
    model = spec.compile()
    spec.add_key(name="home", qpos=[0.0] * model.nq, ctrl=[0.0] * model.nu)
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
