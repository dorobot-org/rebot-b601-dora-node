"""Gravity model (arms/b601_rs.dynamics.xml, generated from the vendor URDF without meshes)."""

import mujoco
import numpy as np
import pytest
from conftest import REPO, URDF, needs_vendor

from b601_rs_node.gravity import GravityModel

DYN = REPO / "arms" / "b601_rs.dynamics.xml"


@needs_vendor
def test_dynamics_model_is_current():
    from tools.build_dynamics import build_dynamics

    assert DYN.read_text() == build_dynamics(URDF)


@needs_vendor
def test_matches_full_urdf_model():
    from tools.build_sim import compile_urdf

    full = compile_urdf(URDF)
    data = mujoco.MjData(full)
    grav = GravityModel(DYN)
    rng = np.random.default_rng(2)
    for _ in range(30):
        q = rng.uniform(full.jnt_range[:6, 0], full.jnt_range[:6, 1])
        data.qpos[:] = 0
        data.qpos[:6] = q
        mujoco.mj_forward(full, data)
        assert np.allclose(grav.torque(q), data.qfrc_bias[:6], atol=1e-4)


def test_matches_what_the_real_arm_showed():
    # P3 (2026-12-02), target a: the elbow sagged 0.040 rad at kp 150 (6.0 Nm), wrist pitch 0.013 at kp 50
    g = GravityModel(DYN).torque([0.025, 0.032, 0.010, -0.013, 0.014, 0.0])
    assert g[2] == pytest.approx(6.8, abs=0.3)
    assert g[3] == pytest.approx(2.0, abs=0.2)
    assert abs(g[0]) < 1e-6  # the base joint's axis is vertical


def test_wrong_length_refused():
    with pytest.raises(ValueError):
        GravityModel(DYN).torque([0.0] * 5)
