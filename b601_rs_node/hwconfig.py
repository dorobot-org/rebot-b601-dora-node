"""config/b601_rs.hw.yaml: the CAN bus, the motors and the motor -> joint mapping."""

from dataclasses import dataclass
from pathlib import Path
from typing import Tuple

import yaml


@dataclass(frozen=True)
class MotorCfg:
    joint: str
    can_id: int
    feedback_id: int
    model: str
    kp: float
    kd: float
    max_gravity_torque: float  # Nm: the gravity feedforward sent to this motor is clipped to +-this
    direction: float  # joint = direction * motor + offset
    offset: float

    def to_joint(self, motor_pos: float) -> float:
        return self.direction * motor_pos + self.offset

    def to_motor(self, joint_pos: float) -> float:
        return (joint_pos - self.offset) * self.direction


@dataclass(frozen=True)
class HwConfig:
    channel: str
    control_hz: float
    damp_kd_scale: float
    max_tracking_error: float
    tracking_breach_ticks: int
    stale_feedback_ticks: int
    limit_tolerance: float
    max_temperature_c: float
    rest_joints: Tuple[str, ...]  # gravity-loaded joints: unpowered they fall; on exit they are brought to rest
    rest_positions: Tuple[float, ...]  # their rest positions (rad), in the order of rest_joints
    rest_tolerance: float  # rad: such a joint is at rest within this of its rest position
    exit_lower_speed: float  # rad/s: peak speed of the powered lowering on exit
    exit_lower_max_s: float  # s: the lowering takes at most this long
    motors: Tuple[MotorCfg, ...]

    @property
    def joints(self) -> Tuple[str, ...]:
        return tuple(m.joint for m in self.motors)


_TOP = ("channel", "control_hz", "damp_kd_scale", "max_tracking_error", "tracking_breach_ticks",
        "stale_feedback_ticks", "limit_tolerance", "max_temperature_c", "rest_pose", "rest_tolerance",
        "exit_lower_speed", "exit_lower_max_s", "motors")
_MOTOR = ("joint", "can_id", "feedback_id", "model", "kp", "kd", "max_gravity_torque", "direction", "offset")


def load_hw_config(path: Path) -> HwConfig:
    data = yaml.safe_load(Path(path).read_text())
    if set(data) != set(_TOP):
        raise ValueError(f"{path}: keys {sorted(data)}, expected {sorted(_TOP)}")
    motors = []
    for i, m in enumerate(data["motors"]):
        if set(m) != set(_MOTOR):
            raise ValueError(f"{path}: motors[{i}] keys {sorted(m)}, expected {sorted(_MOTOR)}")
        if m["direction"] not in (1.0, -1.0, 1, -1):
            raise ValueError(f"{path}: motors[{i}].direction must be 1 or -1")
        motors.append(MotorCfg(m["joint"], int(m["can_id"]), int(m["feedback_id"]), str(m["model"]),
                               float(m["kp"]), float(m["kd"]), float(m["max_gravity_torque"]),
                               float(m["direction"]), float(m["offset"])))
    for key, lo, hi in (("rest_tolerance", 0.0, 0.2), ("exit_lower_speed", 0.05, 1.0), ("exit_lower_max_s", 2.0, 6.0)):
        if not lo <= float(data[key]) <= hi:  # exit_lower_max_s: the exit (8 s) keeps >= 2 s of damping
            raise ValueError(f"{path}: {key} {data[key]} outside [{lo}, {hi}]")
    joints = [m.joint for m in motors]
    pose = data["rest_pose"]
    if not isinstance(pose, dict) or not pose or any(j not in joints for j in pose):
        raise ValueError(f"{path}: rest_pose {pose} must map joints of {joints} to rest positions")
    rest = tuple(j for j in joints if j in pose)  # in joint order
    rest_q = tuple(float(pose[j]) for j in rest)
    return HwConfig(str(data["channel"]), float(data["control_hz"]), float(data["damp_kd_scale"]),
                    float(data["max_tracking_error"]), int(data["tracking_breach_ticks"]),
                    int(data["stale_feedback_ticks"]), float(data["limit_tolerance"]),
                    float(data["max_temperature_c"]), rest, rest_q, float(data["rest_tolerance"]),
                    float(data["exit_lower_speed"]), float(data["exit_lower_max_s"]), tuple(motors))
