"""Motor 7 as a gripper: the hardware layer under dora-moveit's GripperCore.

Opening is the contract's gripper position: 1 fully open, 0 closed (``GripperCfg`` maps it to motor rad).

- ``measure()`` reads the bus state after the shared poll (``opening``, ``raw_opening``, ``temp_c``, ``fresh``);
  ``read(now)`` judges it like the arm's ``ArmController.read``: ``"link_lost"`` (missing, or not fresh for
  ``stale_feedback_ticks`` measures in a row), ``"over_temperature:gripper"``, ``"tracking_error:gripper"``
  (command and measurement further apart than ``max_tracking_error`` for ``tracking_breach_ticks`` reads in a
  row, checked only while ``hold`` or ``move``), else ``None``.
- ``hold``/``move``/``damp`` set what ``send`` sends (one MIT frame per call, returning True; mode ``"none"``: nothing,
  False).
  ``hold`` commands the opening given (callers holding where the gripper is pass ``raw_opening``: a reading
  outside [0, 1], jaws past a calibrated end, is held where it is, not moved to the clipped value). ``move``
  ramps the command toward the target at ``max_speed`` per second of measured time since the last ``send`` (the
  step clamped to ``MAX_DT_PERIODS`` periods, as the arm's ``drive``), and never more than ``max_lead`` ahead of
  the measured opening in the direction of travel: that bounds the closing force on an object (kp * lead). A
  ``move`` that follows anything but a ``move``, or that reverses direction, starts from the measured opening,
  not from an earlier (squeezed or leading) command; its target is clipped to [0, 1]. The direction, the reversal
  test and the lead bound all use ``raw_opening`` (unclipped): from a reading past a calibrated end the command
  ramps one step at a time and never leads that reading by more than ``max_lead``. ``damp`` is kp 0, kd
  ``cfg.kd``.
- ``check_start()``: the enable's calibration check, only with a ``start_tol`` (the node gives
  ``GRIPPER_START_TOL`` on the real bus, none on the fake one). A reading outside [0, 1] by more than ``start_tol``
  (or not a number) means the config's ``open_pos`` / ``closed_pos`` do not match the gripper: ``RuntimeError``
  (recalibrate in bring-up P9), raised by ``ArmController.enable`` before any motor is enabled.
"""

from typing import Optional

from b601_rs_node.bus import GRIPPER
from b601_rs_node.controller import MAX_DT_PERIODS

GRIPPER_START_TOL = 0.15  # opening: on the real bus, a reading further than this outside [0, 1] refuses the enable


class GripperMotor:
    def __init__(self, bus, cfg, max_temperature_c: float, stale_feedback_ticks: int,
                 tracking_breach_ticks: int, period: float = 0.02, start_tol: Optional[float] = None):
        """``period``: the control period (1 / HwConfig.control_hz) the time step is clamped by; ``start_tol``:
        ``check_start``'s tolerance (opening), ``None``: no check."""
        self.bus = bus
        self.cfg = cfg
        self.max_temperature_c = max_temperature_c
        self.stale_feedback_ticks = stale_feedback_ticks
        self.tracking_breach_ticks = tracking_breach_ticks
        self.period = period
        self.start_tol = start_tol
        self.opening = 0.0  # last measured opening, clipped to [0, 1] (what is reported)
        self.raw_opening = 0.0  # unclipped (fault checks, holds where measured, a move's start)
        self.temp_c = 0.0
        self.cmd: Optional[float] = None  # opening last commanded
        self.effort: Optional[float] = None  # None: cfg.default_effort
        self.mode = "none"  # "hold" | "move" | "damp" | "none"
        self.fault_detail: Optional[str] = None
        self._target = 0.0  # the move's target
        self._missing = True
        self.fresh = False  # the last ``measure`` read a fresh frame (contract 1.2: its frame time, ArmController)
        self._stale = 0
        self._breach = 0
        self._t_send: Optional[float] = None

    # ---------------------------------------------------------------- reading
    def measure(self) -> bool:
        """Read the bus state (after the shared poll). False: the motor is missing."""
        st = self.bus.state(GRIPPER)
        self._missing = st is None
        if st is None:
            self.fresh = False
            self._stale += 1
            return False
        pos, _vel, t_mos, fresh = st
        self.fresh = bool(fresh)
        self._stale = 0 if fresh else self._stale + 1
        self.raw_opening = self.cfg.to_opening(pos)
        self.opening = min(max(self.raw_opening, 0.0), 1.0)
        self.temp_c = t_mos
        return True

    def read(self, now: float) -> Optional[str]:
        """Judge the last ``measure`` (see the module docstring). ``None``: all well."""
        if self._missing or self._stale >= self.stale_feedback_ticks:
            self.fault_detail = ("no feedback from gripper" if self._missing else
                                 f"no fresh feedback from gripper for {self.stale_feedback_ticks} reads")
            return "link_lost"
        if self.temp_c > self.max_temperature_c:
            self.fault_detail = f"gripper {self.temp_c:.1f} C (above {self.max_temperature_c} C)"
            return "over_temperature:gripper"
        if self.mode in ("hold", "move") and self.cmd is not None:
            err = abs(self.cmd - self.raw_opening)
            self._breach = self._breach + 1 if err > self.cfg.max_tracking_error else 0
            if self._breach >= self.tracking_breach_ticks:
                self.fault_detail = f"gripper tracking error {err:.3f} opening for {self._breach} reads"
                return "tracking_error:gripper"
        else:
            self._breach = 0
        return None

    def check_start(self) -> None:
        """The enable's calibration check (module docstring): raises ``RuntimeError`` when the last ``measure`` is
        outside [0, 1] by more than ``start_tol``; nothing without a ``start_tol``."""
        if self.start_tol is None:
            return
        raw, cfg = self.raw_opening, self.cfg
        if not -self.start_tol <= raw <= 1.0 + self.start_tol:  # a NaN reading is refused too
            raise RuntimeError(
                f"gripper (motor {cfg.can_id}) reads opening {raw:.3f} (motor {cfg.to_motor(raw):.3f} rad), outside "
                f"[0, 1] by more than {self.start_tol}: the hardware config's open_pos {cfg.open_pos} / closed_pos "
                f"{cfg.closed_pos} do not match the gripper. Motors not enabled; recalibrate in bring-up step P9 "
                f"(motors off: tools/read_state.py --gripper)")

    def reset_stale(self) -> None:
        """Forget the stale reads counted so far: at start (``ArmController._seed``), as for the joints."""
        self._stale = 0

    # ---------------------------------------------------------------- settings
    def hold(self, opening: float, effort: Optional[float] = None) -> None:
        self.mode, self.cmd, self.effort = "hold", opening, effort

    def move(self, opening: float, effort: Optional[float] = None) -> None:
        target = min(max(opening, 0.0), 1.0)
        # The ramp starts from where the gripper is: when the previous setting was not a move, and on a reversal
        # (the target on the other side of the measured opening than the command, e.g. opening right after a close
        # stalled on an object, with the command max_lead past the contact): no wait for the command to come back.
        raw = self.raw_opening
        if self.mode != "move" or self.cmd is None or (target - raw) * (self.cmd - raw) < 0:
            self.cmd = self.raw_opening  # unclipped: from a reading outside [0, 1] too, one step, no jump
        self.mode, self._target, self.effort = "move", target, effort

    def damp(self) -> None:
        self.mode = "damp"

    # ---------------------------------------------------------------- sending
    def send(self, now: float) -> bool:
        """One MIT frame for the current setting (nothing in mode ``none``). True: a frame went out."""
        dt = self.period if self._t_send is None else min(max(now - self._t_send, 0.0),
                                                          MAX_DT_PERIODS * self.period)
        self._t_send = now
        cfg = self.cfg
        if self.mode == "none":
            return False
        if self.mode == "damp":
            self.bus.send_mit(GRIPPER, cfg.to_motor(self.opening), 0.0, 0.0, cfg.kd, 0.0)
            return True
        if self.mode == "move":
            step = cfg.max_speed * dt
            cmd = self._target if self.cmd is None else self.cmd
            cmd += min(max(self._target - cmd, -step), step)
            raw = self.raw_opening  # unclipped: past a calibrated end the bound and the direction are the reading's
            lo, hi = raw - cfg.max_lead, raw + cfg.max_lead
            if self._target >= raw:  # opening: the command leads upward
                cmd = min(cmd, hi)
            else:
                cmd = max(cmd, lo)
            self.cmd = cmd
        effort = cfg.default_effort if self.effort is None else self.effort
        kp = cfg.kp_min + (cfg.kp_max - cfg.kp_min) * effort
        self.bus.send_mit(GRIPPER, cfg.to_motor(self.cmd), 0.0, kp, cfg.kd, 0.0)
        return True
