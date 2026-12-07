"""The B601-RS arm description: valid for dora-moveit, equal to the vendor URDF, and the core's own forward
kinematics put the tool where MuJoCo (compiled from the same URDF) puts it."""

import numpy as np
import pytest
import yaml

from conftest import ARM, URDF, needs_vendor
from dora_moveit.description.arm import load_arm_description
from dora_moveit.description.legacy import to_robot_config
from dora_moveit.description.package import load_package
from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics, IKRequest
from dora_moveit.ik_solver.dls import DLSIKSolver

READY = (0.0, 0.52, 0.36, 0.16, 0.0, 0.0)


def test_description_loads():
    d = load_arm_description(ARM)
    c = d.chains[0]
    assert d.name == "b601_rs" and [j.name for j in c.joints] == [f"joint{i}" for i in range(1, 7)]
    assert c.named_poses["home"] == (0.0,) * 6
    assert c.named_poses["ready"] == READY


def test_ready_is_the_start_pose_for_relative_moves():
    """home has joints 2 and 3 on their lower limits (0), so a relative move down or back from it has no solution.
    ready is home moved 4 cm forward and 8 cm up with the tool still level (joint4 = joint2 - joint3): from there the
    core's IK reaches 5 cm in every base-frame direction, keeping the tool orientation, with small joint changes."""
    d = load_arm_description(ARM)
    c = d.chains[0]
    config = to_robot_config(d)
    fk, ik = ForwardKinematics(config), DLSIKSolver(config=config)
    q_home, q_ready = np.array(c.named_poses["home"]), np.array(c.named_poses["ready"])
    p_home, r_home = fk.compute_fk(q_home)
    p_ready, r_ready = fk.compute_fk(q_ready)
    assert np.allclose(r_ready, r_home, atol=1e-9)
    assert np.allclose(p_ready - p_home, [0.04, 0.0, 0.08], atol=0.005)
    for axis in range(3):
        for sign in (1.0, -1.0):
            target = p_ready + sign * 0.05 * np.eye(3)[axis]
            result = ik.solve(IKRequest(target_position=target, seed_joints=q_ready))
            where = f"{'xyz'[axis]} {sign * 0.05:+.2f} m: {result.reason}"
            assert result.success, where
            p, r = fk.compute_fk(result.joint_positions)
            assert np.linalg.norm(p - target) <= 1e-3, where
            angle = np.arccos(np.clip((np.trace(r @ r_ready.T) - 1.0) / 2.0, -1.0, 1.0))
            assert angle <= np.radians(0.5), where
            assert np.max(np.abs(result.joint_positions - q_ready)) <= 0.4, where


def test_package_manifest_loads():
    pkg = load_package(ARM.parents[1])
    assert pkg.name == "rebot-b601-rs-dora-node" and pkg.arm("b601_rs").name == "b601_rs"
    # contract 1.2 / port types 2.3: the node stamps its outputs, which a 1.1 core refuses
    assert pkg.requires == {"arm_description": ">=1.0,<2", "port_types": ">=2.3,<3",
                            "arm_controller_contract": ">=1.2,<2", "package_manifest": ">=1.2,<2"}


@needs_vendor
def test_description_is_current():
    from tools.urdf_to_description import description_from_urdf

    assert yaml.safe_load(ARM.read_text()) == description_from_urdf(URDF)


@needs_vendor
def test_limits_inside_urdf_and_vendor_limits():
    from tools.urdf_to_description import VENDOR_LIMITS_DEG, urdf_joints

    c = load_arm_description(ARM).chains[0]
    for j, u, (lo_deg, hi_deg) in zip(c.joints, urdf_joints(URDF), VENDOR_LIMITS_DEG):
        assert u["lower"] <= j.lower < j.upper <= u["upper"], j.name
        assert np.radians(lo_deg) <= j.lower and j.upper <= np.radians(hi_deg), j.name


@needs_vendor
def test_core_fk_matches_mujoco():
    import mujoco
    from tools.build_sim import compile_urdf

    model = compile_urdf(URDF)
    data = mujoco.MjData(model)
    fk = ForwardKinematics(to_robot_config(load_arm_description(ARM)))
    tool = model.body("gripper_end").id
    rng = np.random.default_rng(0)
    lower, upper = fk_limits = (np.array([j.lower for j in load_arm_description(ARM).chains[0].joints]),
                                np.array([j.upper for j in load_arm_description(ARM).chains[0].joints]))
    for _ in range(50):
        q = rng.uniform(lower, upper)
        data.qpos[:6] = q
        mujoco.mj_kinematics(model, data)
        pos, _ = fk.compute_fk(q)
        assert np.allclose(pos, data.xpos[tool], atol=1e-6), (q, pos, data.xpos[tool])
