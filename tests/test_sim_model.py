"""The generated MuJoCo model has the layout the arm description assumes (no simulation layout fields)."""

import mujoco
import numpy as np
from conftest import URDF, needs_vendor

from tools.build_sim import ARM_JOINTS, build


@needs_vendor
def test_sim_model_layout():
    model = mujoco.MjModel.from_xml_string(build(URDF))
    assert model.nu == 6
    assert [model.joint(i).name for i in range(6)] == list(ARM_JOINTS)
    assert [int(model.jnt_qposadr[i]) for i in range(6)] == list(range(6))
    assert [model.actuator(i).trnid[0] for i in range(6)] == list(range(6))
    assert model.nkey == 1
    assert np.allclose(model.key_qpos[0], 0.0)


@needs_vendor
def test_no_self_contacts_anywhere():
    # Mesh convex hulls of neighbouring links overlap (base_link and link1 by 1 cm at home): self-contacts
    # would hold joints back. The simulation leaves self-collision to the planner; the arm still hits the floor.
    model = mujoco.MjModel.from_xml_string(build(URDF))
    data = mujoco.MjData(model)
    rng = np.random.default_rng(0)
    for _ in range(20):
        data.qpos[:6] = rng.uniform(model.jnt_range[:6, 0], model.jnt_range[:6, 1])
        mujoco.mj_forward(model, data)
        floor = model.geom("floor").id
        assert all(floor in (c.geom1, c.geom2) for c in data.contact[: data.ncon])
