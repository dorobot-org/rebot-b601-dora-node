"""Gravity torque of the B601-RS arm joints at a joint position, from arms/b601_rs.dynamics.xml (MuJoCo).

torque(q) is what the motors must supply to hold the arm still at q (MuJoCo's bias force at zero velocity),
in joint space, joints 1-6 in description order. The gripper fingers are taken at 0.
"""

from pathlib import Path

import numpy as np

ARM_JOINTS = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


class GravityModel:
    def __init__(self, path: Path):
        import mujoco

        self._mj = mujoco
        self.model = mujoco.MjModel.from_xml_path(str(path))
        self.data = mujoco.MjData(self.model)
        names = tuple(self.model.joint(i).name for i in range(6))
        if names != ARM_JOINTS or list(self.model.jnt_qposadr[:6]) != list(range(6)):
            raise ValueError(f"{path}: first joints {names}, expected {ARM_JOINTS} at qpos 0-5")

    def torque(self, q) -> np.ndarray:
        q = np.asarray(q, dtype=float).reshape(-1)
        if q.shape != (6,):
            raise ValueError(f"gravity: {q.size} joint values, expected 6")
        self.data.qpos[:] = 0.0
        self.data.qpos[:6] = q
        self.data.qvel[:] = 0.0
        self._mj.mj_forward(self.model, self.data)
        return self.data.qfrc_bias[:6].copy()

    __call__ = torque
