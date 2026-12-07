"""config/b601_rs.hw.yaml: the CAN bus, the motors and the motor -> joint mapping."""

import math
from dataclasses import dataclass
from pathlib import Path
from typing import Optional, Tuple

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
class GripperCfg:
    """The end effector on motor 7. Opening: 1 fully open .. 0 closed (the contract's gripper position)."""
    can_id: int
    feedback_id: int
    model: str
    open_pos: float  # motor rad at opening 1
    closed_pos: float  # motor rad at opening 0
    calibrated: bool  # False until bring-up P9: the real bus refuses to drive the gripper
    kp_min: float  # MIT kp at effort 0; kp_max at effort 1 (linear between)
    kp_max: float
    kd: float
    default_effort: float  # used when a command's effort is null
    max_speed: float  # opening per second: the command moves toward the target at most this fast
    max_lead: float  # opening: the command never leads the measured opening by more
    squeeze: float  # opening: held past the contact position while blocked
    reached_tol: float  # opening
    stall_eps: float  # opening
    stall_s: float  # s
    max_tracking_error: float  # opening between command and measurement -> tracking_error:gripper

    def to_opening(self, motor_pos: float) -> float:
        """Motor rad -> opening (not clipped)."""
        return (motor_pos - self.closed_pos) / (self.open_pos - self.closed_pos)

    def to_motor(self, opening: float) -> float:
        return self.closed_pos + opening * (self.open_pos - self.closed_pos)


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
    gripper: Optional[GripperCfg] = None  # None: the config has no gripper section

    @property
    def joints(self) -> Tuple[str, ...]:
        return tuple(m.joint for m in self.motors)


_TOP = ("channel", "control_hz", "damp_kd_scale", "max_tracking_error", "tracking_breach_ticks",
        "stale_feedback_ticks", "limit_tolerance", "max_temperature_c", "rest_pose", "rest_tolerance",
        "exit_lower_speed", "exit_lower_max_s", "motors")
_GRIPPER = ("can_id", "feedback_id", "model", "open_pos", "closed_pos", "calibrated", "kp_min", "kp_max", "kd",
            "default_effort", "max_speed", "max_lead", "squeeze", "reached_tol", "stall_eps", "stall_s",
            "max_tracking_error")
_MOTOR = ("joint", "can_id", "feedback_id", "model", "kp", "kd", "max_gravity_torque", "direction", "offset")


def load_hw_config(path: Path) -> HwConfig:
    data = yaml.safe_load(Path(path).read_text())
    if set(data) - {"gripper"} != set(_TOP):
        raise ValueError(f"{path}: keys {sorted(data)}, expected {sorted(_TOP)} (and optionally gripper)")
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
    gripper = _load_gripper(path, data["gripper"], motors) if "gripper" in data else None
    return HwConfig(str(data["channel"]), float(data["control_hz"]), float(data["damp_kd_scale"]),
                    float(data["max_tracking_error"]), int(data["tracking_breach_ticks"]),
                    int(data["stale_feedback_ticks"]), float(data["limit_tolerance"]),
                    float(data["max_temperature_c"]), rest, rest_q, float(data["rest_tolerance"]),
                    float(data["exit_lower_speed"]), float(data["exit_lower_max_s"]), tuple(motors), gripper)


def _load_gripper(path, g, motors) -> GripperCfg:
    if not isinstance(g, dict) or set(g) != set(_GRIPPER):
        keys = sorted(g) if isinstance(g, dict) else g
        raise ValueError(f"{path}: gripper keys {keys}, expected {sorted(_GRIPPER)}")
    if not isinstance(g["calibrated"], bool):
        raise ValueError(f"{path}: gripper.calibrated must be true or false")
    cfg = GripperCfg(int(g["can_id"]), int(g["feedback_id"]), str(g["model"]), float(g["open_pos"]),
                     float(g["closed_pos"]), g["calibrated"], float(g["kp_min"]), float(g["kp_max"]),
                     float(g["kd"]), float(g["default_effort"]), float(g["max_speed"]), float(g["max_lead"]),
                     float(g["squeeze"]), float(g["reached_tol"]), float(g["stall_eps"]), float(g["stall_s"]),
                     float(g["max_tracking_error"]))
    for key in _GRIPPER:  # every number of the section: NaN or infinity (YAML .nan, .inf) slips past checks below
        value = getattr(cfg, key)
        if isinstance(value, float) and not math.isfinite(value):
            raise ValueError(f"{path}: gripper.{key} {value} must be a finite number")
    if cfg.can_id in {m.can_id for m in motors}:
        raise ValueError(f"{path}: gripper.can_id {cfg.can_id} is a joint's motor id")
    if {cfg.feedback_id} != {m.feedback_id for m in motors}:
        raise ValueError(f"{path}: gripper.feedback_id {cfg.feedback_id} must equal the joints' "
                         f"{sorted({m.feedback_id for m in motors})}")
    if cfg.open_pos == cfg.closed_pos:
        raise ValueError(f"{path}: gripper.open_pos and closed_pos must differ (no stroke)")
    if not 0.0 <= cfg.kp_min <= cfg.kp_max:
        raise ValueError(f"{path}: gripper.kp_min {cfg.kp_min} must be in [0, kp_max {cfg.kp_max}]")
    if cfg.kd < 0.0:
        raise ValueError(f"{path}: gripper.kd {cfg.kd} must be >= 0")
    if not 0.0 <= cfg.default_effort <= 1.0:
        raise ValueError(f"{path}: gripper.default_effort {cfg.default_effort} outside [0, 1]")
    for key in ("max_speed", "reached_tol", "stall_eps", "stall_s"):
        if not getattr(cfg, key) > 0.0:
            raise ValueError(f"{path}: gripper.{key} {getattr(cfg, key)} must be > 0")
    if not 0.0 < cfg.squeeze < cfg.max_lead < cfg.max_tracking_error:
        raise ValueError(f"{path}: gripper.squeeze {cfg.squeeze} must satisfy 0 < squeeze < max_lead "
                         f"{cfg.max_lead} < max_tracking_error {cfg.max_tracking_error}")
    return cfg
