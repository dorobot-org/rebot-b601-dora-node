"""The B601-RS arm description: valid for dora-moveit, equal to the vendor URDF, and the core's own forward
kinematics put the tool where MuJoCo (compiled from the same URDF) puts it."""

import numpy as np
import pytest
import yaml

from conftest import ARM, URDF, needs_vendor
from dora_moveit.description.arm import load_arm_description
from dora_moveit.description.legacy import to_robot_config
from dora_moveit.description.package import load_package
from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics


def test_description_loads():
    d = load_arm_description(ARM)
    c = d.chains[0]
    assert d.name == "b601_rs" and [j.name for j in c.joints] == [f"joint{i}" for i in range(1, 7)]
    assert c.named_poses["home"] == (0.0,) * 6


def test_package_manifest_loads():
    pkg = load_package(ARM.parents[1])
    assert pkg.name == "rebot-b601-rs-dora-node" and pkg.arm("b601_rs").name == "b601_rs"
    assert pkg.requires == {"arm_description": ">=1.0,<2", "port_types": ">=2.0,<3",
                            "arm_controller_contract": ">=1.0,<2"}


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
