"""ArmController: setpoint control of the B601-RS over a bus, with the safety the node relies on.

- start(enable=False) only reads; start(enable=True) holds the measured position (no motion at start).
- A target outside the joint limits, or of the wrong length, is rejected (never clamped) and latches a fault;
  the arm holds its last command until release().
- The first target after start() or release() must be within START_TOLERANCE of the measured position:
  dora-moveit's executor sends SAFE_CONFIG on its first tick wherever the arm is, and that jump is refused.
- Each tick the command moves toward the target by at most velocity * dt per joint.
- Missing feedback or a tracking error beyond the limit latches an estop: every motor gets kp = 0 and a damping
  kd (the arm sinks slowly under gravity, it does not fall freely). Only release() clears it, re-seeding the
  command at the measured position.
- close() only disables the motors.
"""

from typing import Optional

import numpy as np

START_TOLERANCE = 0.05  # rad

class ArmController:
    def __init__(self, bus, hw, lower, upper, max_velocity, gravity=None):
        """gravity: q (joint space) -> gravity torque (joint space), sent as feedforward while holding; None: none."""
        self.bus, self.hw = bus, hw
        self.gravity = gravity
        self.lower = np.asarray(lower, dtype=float)
        self.upper = np.asarray(upper, dtype=float)
        self.vmax = np.asarray(max_velocity, dtype=float)
        self.dt = 1.0 / hw.control_hz
        n = len(hw.motors)
        if not (len(self.lower) == len(self.upper) == len(self.vmax) == n):
            raise ValueError(f"limits for {len(self.lower)} joints, hardware has {n}")
        self.enabled = False
        self.estopped = False
        self.fault: Optional[str] = None
        self.cmd = self.target = None
        self.q = np.zeros(n)
        self.qd = np.zeros(n)
        self.temps = np.zeros(n)
        self._stale = np.zeros(n, dtype=int)
        self._breach = 0
        self._first = True

    # ---------------------------------------------------------------- reading
    def _read(self):
        self.bus.request_all()
        self.bus.poll()
        missing = []
        for i, m in enumerate(self.hw.motors):
            st = self.bus.state(m.joint)
            if st is None:
                missing.append(m.joint)
                self._stale[i] += 1
                continue
            pos, vel, t_mos, fresh = st
            self._stale[i] = 0 if fresh else self._stale[i] + 1
            self.q[i] = m.to_joint(pos)
            self.qd[i] = m.direction * vel
            self.temps[i] = t_mos
        return missing

    # ---------------------------------------------------------------- lifecycle
    def start(self, enable: bool) -> None:
        self.bus.open()
        self._seed()
        if enable:
            self.enable()

    def enable(self) -> None:
        """Power the motors (after start): reads again, then holds where the arm is."""
        self._seed()
        self.bus.set_mode_mit()
        self.bus.enable_all()
        self.enabled = True
        self._send_hold()

    def _seed(self) -> None:
        missing = self._read()
        if missing:
            raise RuntimeError(f"no feedback from {', '.join(missing)}: check power, CAN wiring and motor IDs")
        self._stale[:] = 0
        self.cmd = self.q.copy()
        self.target = self.q.copy()

    def close(self) -> None:
        self.bus.close()
        self.enabled = False

    # ---------------------------------------------------------------- commands
    def set_target(self, q) -> bool:
        q = np.asarray(q, dtype=float).reshape(-1)
        if self.estopped or self.fault is not None or not self.enabled:
            return False
        if q.shape != self.lower.shape:
            self.fault = f"command has {q.size} joints, expected {self.lower.size}"
            return False
        # Within limit_tolerance of a limit: clipped to it (an arm resting on a hard stop reads a little past the
        # description's limit, and trajectories start where the arm is). Further out: refused.
        tol = self.hw.limit_tolerance
        bad = [m.joint for m, v, lo, hi in zip(self.hw.motors, q, self.lower, self.upper)
               if not lo - tol <= v <= hi + tol]
        if bad or not np.all(np.isfinite(q)):
            self.fault = f"command outside joint limits: {', '.join(bad) or 'non-finite value'}"
            return False
        q = np.clip(q, self.lower, self.upper)
        if self._first:
            far = float(np.max(np.abs(q - self.q)))
            if far > START_TOLERANCE:
                self.fault = (f"first command is {far:.3f} rad from the measured position "
                              f"(more than {START_TOLERANCE}): refused, the arm holds")
                return False
            self._first = False
        self.target = q
        return True

    def estop(self, reason: str) -> None:
        self.estopped = True
        if self.fault is None:
            self.fault = reason

    def release(self) -> bool:
        if self._read():
            return False
        self.cmd = self.q.copy()
        self.target = self.q.copy()
        self.estopped = False
        self.fault = None
        self._stale[:] = 0
        self._breach = 0
        self._first = True
        return True

    # ---------------------------------------------------------------- control
    def tick(self):
        missing = self._read()
        if not self.enabled:
            return self.q.copy(), self.qd.copy()
        stale = [m.joint for m, n in zip(self.hw.motors, self._stale) if n >= self.hw.stale_feedback_ticks]
        if missing or stale:
            self.estop(f"no feedback from {', '.join(sorted(set(missing + stale)))}")
        hot = [f"{m.joint} {t:.1f} C" for m, t in zip(self.hw.motors, self.temps) if t > self.hw.max_temperature_c]
        if hot:
            self.estop(f"over temperature (> {self.hw.max_temperature_c} C): {', '.join(hot)}")
        if not self.estopped:
            step = np.clip(self.target - self.cmd, -self.vmax * self.dt, self.vmax * self.dt)
            self.cmd = self.cmd + step
            err = float(np.max(np.abs(self.cmd - self.q)))
            self._breach = self._breach + 1 if err > self.hw.max_tracking_error else 0
            if self._breach >= self.hw.tracking_breach_ticks:
                self.estop(f"tracking error {err:.3f} rad for {self._breach} ticks")
        if self.estopped:
            self._send_damp()
        else:
            self._send_hold()
        return self.q.copy(), self.qd.copy()

    def _send_hold(self):
        tau = self._gravity_ff()
        for m, c, t in zip(self.hw.motors, self.cmd, tau):
            self.bus.send_mit(m.joint, m.to_motor(c), 0.0, m.kp, m.kd, t)

    def _gravity_ff(self):
        """Gravity torque at the measured position, per motor (motor direction applied), clipped per motor."""
        if self.gravity is None:
            return np.zeros(len(self.hw.motors))
        g = np.asarray(self.gravity(self.q.copy()), dtype=float)
        return np.array([m.direction * float(np.clip(gi, -m.max_gravity_torque, m.max_gravity_torque))
                         for m, gi in zip(self.hw.motors, g)])

    def _send_damp(self):
        for m in self.hw.motors:
            self.bus.send_mit(m.joint, 0.0, 0.0, 0.0, m.kd * self.hw.damp_kd_scale, 0.0)

    def status(self) -> dict:
        return {"enabled": self.enabled, "estop": self.estopped, "fault": self.fault,
                "max_temp_c": float(np.max(self.temps)) if self.temps.size else None}
