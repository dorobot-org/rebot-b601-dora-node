"""ArmController: the B601-RS hardware layer. It reads the motors and sends what it is told; it decides nothing.

What to do (start, refuse, latch, release) is decided by the contract core (``b601_rs_node.adapter``). This layer:

- ``start(enable=False)`` only reads; ``start(enable=True)`` reads every joint first (any missing: it does not
  enable), then powers the motors and holds the measured position (no motion at start).
- Frame times (contract 1.2 stamps): a motor answers each request (an MIT frame; with the motors off, the read
  request) with one status frame. A fresh frame is taken as the answer to the motor's latest request, so its frame
  time is the ``CLOCK_MONOTONIC`` ns just before that request went out (the position is measured at or after it),
  with the time to the end of the poll that received it as its uncertainty. This holds while a motor answers before
  its next request (one control period, 20 ms); a later answer would be stamped up to one period late. The gripper
  (motor 7) gets its frame time the same way, from its own read request and frames (``gripper_read_ns``).
- ``read(now)`` reads once and judges the feedback: ``"link_lost"`` (a motor missing, or no fresh feedback for
  ``stale_feedback_ticks`` reads in a row), ``"over_temperature:<joint>"`` (above ``max_temperature_c``),
  ``"tracking_error:<joint>"`` (command and measurement further apart than ``max_tracking_error`` for
  ``tracking_breach_ticks`` reads in a row, checked only while holding or tracking). ``None``: all well.
- ``drive(kind, target, now)``: ``hold`` / ``estop`` hold ``target`` (kp as configured, gravity feedforward at the
  measured position, see below); ``track`` moves the command toward ``target`` with at most the description's velocity
  and acceleration (none in the description: full speed in ``FULL_SPEED_S``), over the measured time since the last
  ``drive`` (clamped to ``MAX_DT_PERIODS`` control periods, so a stall does not make a jump); a target within
  ``limit_tolerance`` outside a joint limit is clipped to it (the arm rests on hard stops a little past the
  description's limits), further out is a ``ValueError`` (the core refuses such setpoints first); ``damp``: kp 0 and
  damping only, no feedforward (the arm sinks slowly under gravity); ``none``: nothing. Without ``enable`` nothing is
  ever sent.
- Gravity feedforward: none from ``enable`` until the first ``track`` (or ``start_feedforward()``), then ramped
  in over ``FF_RAMP_S`` and kept until the motors are disabled. At rest the hard stops and friction hold the arm;
  the full feedforward from enable lifted it 0.006-0.008 rad (P6 A1, 2026-12-03: the model over-estimates gravity
  at the rest pose), which the contract forbids at start. An arm enabled while lifted sags under kp alone until
  the first motion (elbow about 0.05 rad, as in P3); every powered step starts from rest.
- ``close(lower)``: if enabled and ``lower`` (the node passes it when nothing is latched: no estop, no hardware
  fault), ``exit_lower`` first brings the rest joints (``hw.rest_pose``) under power to their rest positions; then
  ``exit_damp`` (damp until still); then disable, **only if every rest joint is at rest** (``at_rest``). Still is
  not at rest: in P7 A3 friction held a damped arm lifted, it counted as still, the disable dropped it. An arm not
  at rest, or not seen still after ``exit_damp``'s ``max_s``, is left damping (kp 0), not disabled. A bus error while damping (a dead or
  failing bus) is reported, not raised, and never followed by a disable: the motors are left on the last frame
  that reached them (``damp_failed``). It returns what happened (``EXIT_LINES``).
- ``gripper`` (motor 7, a ``GripperMotor``; ``None``: no gripper, nothing about motor 7 is read or sent): measured
  with the joints on every read (missing at ``start`` / ``enable``: ``RuntimeError`` naming it, before any enable;
  at ``enable`` also ``GripperMotor.check_start``, the real bus's calibration check: a reading outside [0, 1] by
  more than its tolerance raises ``RuntimeError`` before any enable),
  judged apart from the arm (``read`` returns the arm's fault and sets ``gripper_fault``), held where measured from
  ``enable`` on (the reading itself, unclipped: jaws read past a calibrated end are not moved), and its frame (its
  own setting, whatever the arm's kind: it holds while the arm damps) sent after the arm's by every ``drive`` that
  sends the arm one, so the exit carries it. ``close`` first turns a ``move`` into a hold where measured
  (unclipped; its effort kept): stopped while closing or opening, it neither goes on nor opens; a ``hold``
  (a squeeze on an object included) and a ``damp`` stay as they are through the exit. A gripper fault read during
  the exit is handled like the arm's own fault there: the lowering stops, and the gripper damps (fail-closed;
  rule 2 of the README's "The gripper": a gripper fault damps the whole arm and the gripper). When the exit ends
  interrupted or ``damp_failed`` its frame is sent once more. It is disabled with the arm, only by
  ``bus.close()``, i.e. only with the arm at rest (rule 4 there), so a held object is let go at the rest pose;
  otherwise it is left holding (or damping), and the exit lines say which (``exit_line``).
"""

import time
from collections import deque
from functools import partial
from typing import TYPE_CHECKING, Callable, Optional, Tuple

import numpy as np

from b601_rs_node.bus import GRIPPER
from b601_rs_node.console import say

if TYPE_CHECKING:  # not at run time: gripper.py imports this module (MAX_DT_PERIODS)
    from b601_rs_node.gripper import GripperMotor

FULL_SPEED_S = 0.5  # a joint without an acceleration in the description reaches full speed in this time (B4)
MAX_DT_PERIODS = 2.5  # the time step of one drive is at most this many periods (a missed tick + jitter)
MIN_JERK_PEAK = 1.875  # peak speed of a minimum-jerk move = this * distance / duration
EXIT_TOTAL_S = 8.0  # the whole exit (lowering + damping) takes at most this (dora SIGTERMs 10 s after its STOP)
EXIT_SETTLE_S = 1.0  # after the lowering's ramp, the arm gets at most this to reach rest (within exit_lower_max_s)
EXIT_BLOCK_ERROR = 0.08  # rad: a joint this far from its command during the lowering (at kp 150; scaled per joint
EXIT_BLOCK_TORQUE = 12.0  # to this kp * error, at most EXIT_BLOCK_ERROR_MAX: kp 50 -> 0.15 rad) ...
EXIT_BLOCK_ERROR_MAX = 0.15
EXIT_BLOCK_S = 0.2  # ... for this long: the arm is blocked (a hand under it?): stop lowering, damp
UNTRUSTED_BELOW = 0.1  # rad: a rest joint reading more than this below its lower limit is not trusted as at rest
FF_RAMP_S = 0.3  # the gravity feedforward ramps from 0 to full over this time, from the first track
KINDS = ("hold", "track", "estop", "damp", "none")
LEFT_DAMPING = "motors left damping (kp 0)"  # in the lines below; with a gripper it says what motor 7 does too
# close()'s outcome -> (line for the operator, goes to stderr); ArmController.exit_line: as said with a gripper
EXIT_LINES = {
    "disabled": ("motors disabled", False),
    "never_enabled": ("read only: the motors were never enabled", False),
    "not_disabled": ("WARNING: the disable did not reach the motors: they may still be enabled (cut the 48 V)", True),
    "damping": ("WARNING: motors left damping (kp 0), not disabled: support the arm and cut the 48 V once it "
                "rests", True),
    "not_at_rest": ("WARNING: arm not at rest on its stops: motors left damping (kp 0), not disabled — support the "
                    "arm, lower it onto its stops, then cut the 48 V", True),
    "damp_failed": ("WARNING: damping on exit failed (bus error): motors not disabled, left on the last frame that "
                    "reached them — support the arm and cut the 48 V once it rests", True),
}


class ArmController:
    def __init__(self, bus, hw, lower, upper, max_velocity, max_acceleration=None, gravity=None,
                 clock: Callable[[], float] = time.monotonic, sleep: Callable[[float], None] = time.sleep,
                 gripper: Optional["GripperMotor"] = None, mono_ns: Callable[[], int] = time.monotonic_ns):
        """gravity: q (joint space) -> gravity torque (joint space), sent as feedforward while holding; None: none.

        max_acceleration: per joint (rad/s^2), an entry None (or the whole argument None): velocity / FULL_SPEED_S.
        clock, sleep: for the exit and ``enable``'s gripper frame (``read`` and ``drive`` are given ``now``).
        gripper: motor 7 on the same bus (module docstring); None: no gripper.
        mono_ns: CLOCK_MONOTONIC ns: when each request went out to a motor, and when each poll ended (the frame
        times of the motors' feedback, ``q_read_ns`` and ``q_read_uncertainty_ns``).
        """
        self.bus, self.hw = bus, hw
        self.gripper = gripper
        self.gripper_fault: Optional[str] = None  # the gripper's fault from the last read() (None: well, or none)
        self.gravity = gravity
        self.clock, self.sleep = clock, sleep
        self.lower = np.asarray(lower, dtype=float)
        self.upper = np.asarray(upper, dtype=float)
        self.vmax = np.asarray(max_velocity, dtype=float)
        n = len(hw.motors)
        acc = [None] * n if max_acceleration is None else list(max_acceleration)
        if not (len(self.lower) == len(self.upper) == len(self.vmax) == len(acc) == n):
            raise ValueError(f"limits for {len(self.lower)} joints, hardware has {n}")
        self.amax = np.array([v / FULL_SPEED_S if a is None else float(a) for v, a in zip(self.vmax, acc)])
        self.period = 1.0 / hw.control_hz
        self._rest_idx = [hw.joints.index(j) for j in hw.rest_joints]
        self._rest_q = dict(zip(self._rest_idx, hw.rest_positions))
        bad = [hw.motors[i].joint for i, r in self._rest_q.items() if not self.lower[i] <= r <= self.upper[i]]
        if bad:
            raise ValueError(f"rest_pose outside the joint limits: {', '.join(bad)}")
        # the block limit of the exit lowering, per joint: the same pressing torque (kp * error) for every joint
        self._block_err = np.array([min(max(EXIT_BLOCK_ERROR, EXIT_BLOCK_TORQUE / m.kp), EXIT_BLOCK_ERROR_MAX)
                                    if m.kp > 0 else EXIT_BLOCK_ERROR_MAX for m in hw.motors])
        self.enabled = False
        self.enable_attempted = False
        self.q = np.zeros(n)
        self.qd = np.zeros(n)  # as the motors report it: wrong in scale and sign (README); not used for safety
        self.temps = np.zeros(n)
        self.cmd: Optional[np.ndarray] = None  # the position last commanded
        self.fault_detail: Optional[str] = None  # human-readable detail of the last fault read() returned
        self._w = np.zeros(n)  # the command's velocity while tracking
        self._s_prev: Optional[np.ndarray] = None  # the target of the previous track cycle
        self._s_dot = np.zeros(n)  # its velocity, estimated from its changes (fed forward)
        self._mode = "none"  # the last kind driven
        self._t_drive: Optional[float] = None
        self._stale = np.zeros(n, dtype=int)
        self.mono_ns = mono_ns
        self._sent_ns: list = [None] * n  # per motor: ns just before its latest request went out (MIT or read)
        self._frame_ns: list = [None] * n  # per motor: the frame time of its newest fresh answer (None: none yet)
        self._frame_unc: list = [0] * n  # per motor: that frame time's uncertainty (ns)
        self._g_sent_ns: Optional[int] = None  # the same three for the gripper (motor 7)
        self._g_frame_ns: Optional[int] = None
        self._g_frame_unc = 0
        self._breach = 0
        self.exit_error: Optional[BaseException] = None  # the first bus error while damping on exit
        self._ff_on = False  # the gravity feedforward has been started (first track, or start_feedforward)
        self._ff_level = 0.0  # its share now, 0..1 (ramped in over FF_RAMP_S)

    # ---------------------------------------------------------------- reading
    def _poll(self):
        """Poll the bus once; read every joint, then measure the gripper. Returns the motors without feedback (the
        gripper as ``GRIPPER``)."""
        for i, m in enumerate(self.hw.motors):  # motors off: a read request each (on: the MIT frames sent)
            t = self.mono_ns()
            if self.bus.request(m.joint):
                self._sent_ns[i] = t
        if self.gripper is not None:
            t = self.mono_ns()
            if self.bus.request(GRIPPER):
                self._g_sent_ns = t
        self.bus.poll()
        poll_ns = self.mono_ns()
        missing = []
        for i, m in enumerate(self.hw.motors):
            st = self.bus.state(m.joint)
            if st is None:
                missing.append(m.joint)
                self._stale[i] += 1
                continue
            pos, vel, t_mos, fresh = st
            self._stale[i] = 0 if fresh else self._stale[i] + 1
            # a fresh frame answers the motor's latest request: measured at or after it went out (the frame time),
            # received by the end of this poll (its uncertainty). A stale reading keeps its old frame time: its
            # position is never stamped as fresh.
            if fresh and self._sent_ns[i] is not None:
                self._frame_ns[i] = self._sent_ns[i]
                self._frame_unc[i] = poll_ns - self._sent_ns[i]
            self.q[i] = m.to_joint(pos)
            self.qd[i] = m.direction * vel
            self.temps[i] = t_mos
        if self.gripper is not None:
            if not self.gripper.measure():
                missing.append(GRIPPER)
            elif self.gripper.fresh and self._g_sent_ns is not None:  # as for a joint above
                self._g_frame_ns = self._g_sent_ns
                self._g_frame_unc = poll_ns - self._g_sent_ns
        return missing

    @property
    def q_read_ns(self) -> Optional[int]:
        """CLOCK_MONOTONIC ns of the oldest feedback frame that makes up ``q`` (contract 1.2 ``arm_joint_state``
        stamp): the time its request went out; None until every motor has given a fresh frame at least once."""
        if any(t is None for t in self._frame_ns):
            return None
        return min(self._frame_ns)

    @property
    def q_read_uncertainty_ns(self) -> Optional[int]:
        """The uncertainty of ``q_read_ns``: that of the frame that sets it (the oldest; of several as old, the
        largest), from its request going out to the end of the poll that received it. None with ``q_read_ns``."""
        oldest = self.q_read_ns
        if oldest is None:
            return None
        return max(u for t, u in zip(self._frame_ns, self._frame_unc) if t == oldest)

    @property
    def gripper_read_ns(self) -> Optional[int]:
        """CLOCK_MONOTONIC ns of the gripper's newest fresh feedback frame (the time its request went out): when its
        opening was read (contract 1.2: the ``arm_status`` stamp with a gripper). None without a gripper or before
        its first fresh frame."""
        return None if self.gripper is None else self._g_frame_ns

    @property
    def gripper_read_uncertainty_ns(self) -> Optional[int]:
        """The uncertainty of ``gripper_read_ns`` (from its request going out to the end of the poll that received
        it); None with it."""
        return None if self.gripper_read_ns is None else self._g_frame_unc

    def read(self, now: float) -> Optional[str]:
        """Read once. Returns the arm's hardware fault (see the module docstring) or None; ``q`` and ``temps``
        updated. The gripper's fault (``GripperMotor.read``) is set apart, in ``gripper_fault``."""
        missing = [j for j in self._poll() if j != GRIPPER]
        self.gripper_fault = None if self.gripper is None else self.gripper.read(now)
        hw = self.hw
        stale = [m.joint for m, k in zip(hw.motors, self._stale) if k >= hw.stale_feedback_ticks]
        if missing or stale:
            self.fault_detail = (f"no feedback from {', '.join(missing)}" if missing else
                                 f"no fresh feedback from {', '.join(stale)} for {hw.stale_feedback_ticks} reads")
            return "link_lost"
        hot = int(np.argmax(self.temps))
        if self.temps[hot] > hw.max_temperature_c:
            self.fault_detail = (f"{hw.motors[hot].joint} {self.temps[hot]:.1f} C "
                                 f"(above {hw.max_temperature_c} C)")
            return f"over_temperature:{hw.motors[hot].joint}"
        if self.enabled and self.cmd is not None and self._mode in ("hold", "track", "estop"):
            err = np.abs(self.cmd - self.q)
            worst = int(np.argmax(err))
            self._breach = self._breach + 1 if err[worst] > hw.max_tracking_error else 0
            if self._breach >= hw.tracking_breach_ticks:
                self.fault_detail = f"tracking error {err[worst]:.3f} rad for {self._breach} reads"
                return f"tracking_error:{hw.motors[worst].joint}"
        else:
            self._breach = 0
        return None

    # ---------------------------------------------------------------- lifecycle
    def start(self, enable: bool) -> None:
        self.bus.open()
        self._seed()
        if enable:
            self.enable()

    def enable(self) -> None:
        """Power the motors (after start): reads again (every joint and the gripper, or nothing is enabled), then
        holds where the arm and the gripper are."""
        self._seed()
        if self.gripper is not None:
            self.gripper.check_start()  # the real bus: a reading past an end the config does not explain (P9)
        self.enable_attempted = True  # from here on some motors may be on, even if enabling fails partway
        self.bus.set_mode_mit()
        self.bus.enable_all()
        self.enabled = True
        self._mode = "hold"
        self._ff_on, self._ff_level = False, 0.0  # no feedforward until the first track (module docstring)
        if self.gripper is not None:
            self.gripper.hold(self.gripper.raw_opening)  # where _seed measured it, unclipped: no motion at start
        self._send_hold()
        self._send_gripper(self.clock())

    def start_feedforward(self) -> None:
        """Start ramping the gravity feedforward in (over ``FF_RAMP_S``) without waiting for a ``track``: for a
        hold of a lifted arm (``tools/hold.py``)."""
        self._ff_on = True

    def _seed(self) -> None:
        missing = self._poll()
        if missing:
            raise RuntimeError(f"no feedback from {', '.join(missing)}: check power, CAN wiring and motor IDs")
        self._stale[:] = 0
        if self.gripper is not None:
            self.gripper.reset_stale()
        self.cmd = self.q.copy()

    @property
    def mode(self) -> str:
        """The last kind driven (``hold``, ``track``, ``estop``, ``damp``, ``none``)."""
        return self._mode

    def at_rest(self) -> bool:
        """Every rest joint (``hw.rest_pose``) within its rest band (``_rest_band``)."""
        return all(self._rest_band(i)[0] <= self.q[i] <= self._rest_band(i)[1] for i in self._rest_idx)

    def _on_stop(self, i: int) -> bool:
        """The rest position of joint ``i`` is its lower limit: it rests on a hard stop there."""
        return self._rest_q[i] <= self.lower[i] + 1e-9

    def _rest_band(self, i: int):
        """(lowest, highest) reading of rest joint ``i`` that is at rest: ``hw.rest_tolerance`` either side of its
        rest position; on a hard stop down to ``UNTRUSTED_BELOW`` below it (the stops are 0.022 below the limit;
        further below is a wrong reading, not rest)."""
        r, tol = self._rest_q[i], self.hw.rest_tolerance
        return (r - (UNTRUSTED_BELOW if self._on_stop(i) else tol), r + tol)

    def _rest_report(self) -> str:
        return ", ".join(f"{self.hw.motors[i].joint} {self.q[i]:+.3f}" for i in self._rest_idx)

    def close(self, lower: bool = False) -> str:
        """End: if enabled, lower the arm under power (``exit_lower``, only with ``lower``), damp until still
        (``exit_damp``), then disable if the arm is at rest. Returns what happened:

        - ``"disabled"``: the motors were enabled (or enabling was attempted) and the disable went out;
        - ``"never_enabled"``: read only; the disable went out as a read, nothing was ever powered;
        - ``"not_disabled"``: the bus could not send the disable (reported); the motors may still be enabled;
        - ``"damping"``: the arm was not seen still within ``exit_damp``'s ``max_s``: the motors are left
          enabled with the damp frame (kp 0), because disabling a sinking arm would drop it;
        - ``"not_at_rest"``: still, but a rest joint is not at rest (friction holds the damped arm lifted): left
          damping, never disabled (the disable would drop it);
        - ``"damp_failed"``: a bus error while damping (sending the damp frame or reading) and the arm not seen
          still afterwards, or ``exit_damp`` itself failed: the damp frame is sent once more (best effort) and the
          motors are left on the last frame that reached them, never disabled. A bus that failed once may carry
          the disable and drop a lifted arm; a dead bus (CAN interface down) carries neither, so there is nothing
          to gain from trying the disable after a damping error.

        Never raises for a dead or failing bus (it is reported). An interrupt (KeyboardInterrupt, SystemExit)
        while damping leaves the motors damping and is raised again; one while not enabled closes the bus as usual
        (no MIT frame) and is raised again. The warnings cannot raise (``say``).

        The gripper (if any): a ``move`` is first turned into a hold where it was last measured (the reading itself,
        unclipped; its effort kept): stopped while closing or opening, it neither goes on nor opens. A ``hold`` (a
        squeeze on an object included) and a ``damp`` (its own fault) stay as they are: a held object is let go at
        the rest pose, not during the lowering. The exit's ``drive`` calls carry its frame; a gripper fault read
        during the exit damps it (``exit_lower`` stops as for the arm's fault); the interrupt and ``damp_failed``
        paths send its frame once more after the damp frame. It is disabled only with the others, by
        ``bus.close()``: only with the arm at rest."""
        left = None  # None: disable; "damping" / "not_at_rest" / "damp_failed": leave the motors as they are
        if self.gripper is not None and self.gripper.mode == "move":
            self.gripper.hold(self.gripper.raw_opening, self.gripper.effort)
        try:
            if self.enabled:
                self.exit_error = None
                t0 = self.clock()
                if lower and not self.at_rest():
                    self.exit_lower()
                # the lowering takes at most exit_lower_max_s (<= EXIT_TOTAL_S - 2, hwconfig): >= 2 s of damping
                if not self.exit_damp(max_s=max(2.0, EXIT_TOTAL_S - (self.clock() - t0))):
                    left = "damp_failed" if self.exit_error is not None else "damping"
                elif not self.at_rest():
                    left = "not_at_rest"
                    say(f"[b601_rs] WARNING: arm still but not at rest on its stops ({self._rest_report()}); "
                        f"{self._left_damping()}, not disabled")
        except Exception as e:  # noqa: BLE001 - exit_damp failed outside its own error handling: never disable
            left = "damp_failed"
            say(f"[b601_rs] WARNING: damping on exit failed: {e!r}")
        except BaseException:
            if not self.enabled:  # nothing was damping: never send MIT frames to motors not enabled; close as usual
                try:
                    self.bus.close()
                finally:
                    self.enabled = False
                raise
            try:  # the interrupt may have come before or inside a damp frame: make sure every motor has it
                self._send_damp(with_gripper=True)
            except Exception:  # noqa: BLE001 - a dead bus: nothing more can reach the motors
                pass
            say(f"[b601_rs] WARNING: interrupted while damping on exit; {self._left_damping()} — support the "
                "arm and cut the 48 V once it rests")
            self.bus.close(disable=False)
            raise
        if left == "damp_failed":
            try:  # best effort: if the bus is back, every motor ends on the damp frame (the gripper on its own)
                self._send_damp(with_gripper=True)
            except Exception:  # noqa: BLE001 - still failing: the motors keep the last frame that reached them
                pass
            finally:
                try:
                    self.bus.close(disable=False)
                except Exception:  # noqa: BLE001
                    pass
            return left
        if left in ("damping", "not_at_rest"):
            self.bus.close(disable=False)
            return left
        try:
            sent = self.bus.close()
        finally:
            self.enabled = False
        if not self.enable_attempted:
            return "never_enabled"
        return "not_disabled" if sent is False else "disabled"

    def exit_line(self, outcome: str) -> Tuple[str, bool]:
        """``EXIT_LINES[outcome]`` (line for the operator, goes to stderr); with a gripper, motors left damping are
        said as the joints damping and what the gripper is left doing (``_left_damping``)."""
        text, err = EXIT_LINES[outcome]
        return text.replace(LEFT_DAMPING, self._left_damping()), err

    def _left_damping(self) -> str:
        """What motors not disabled are left doing: ``LEFT_DAMPING``; with a gripper ``joints left damping (kp 0),
        gripper holding`` (or ``gripper damping``, after its fault)."""
        if self.gripper is None:
            return LEFT_DAMPING
        return f"joints left damping (kp 0), gripper {'damping' if self.gripper.mode == 'damp' else 'holding'}"

    def _damp_gripper_on_fault(self) -> None:
        """On exit: a gripper fault from the last ``read`` (``gripper_fault``) damps the gripper, fail-closed, as a
        gripper fault does at any time (rule 2 of the README's "The gripper": the whole arm and the gripper damp);
        reported once."""
        if self.gripper_fault is not None and self.gripper.mode != "damp":
            self.gripper.damp()
            say(f"[b601_rs] WARNING: gripper fault on exit: {self.gripper_fault} ({self.gripper.fault_detail}); "
                "gripper damping (kp 0)")

    def exit_lower(self) -> bool:
        """Bring the rest joints under power (kp, gravity feedforward) to their rest positions (joints 2/3 down to
        their stops, joint 4 to its hanging position), the other joints holding: a straight line in joint space, minimum-jerk in time, peak speed ``hw.exit_lower_speed``, the
        whole lowering (with up to 1 s for the arm to settle) within ``hw.exit_lower_max_s``. A lift too large for
        that is lowered only part of the way (the arm is then left damping, not at rest). Returns True when the
        arm is at rest.

        It starts from a command at rest, never carrying on a motion: while tracking, the command stops where it is
        (a step, as the contract's stop), its velocity dropped; after damping (a released hardware fault) the
        command is stale and the lowering starts from the measured position. A joint resting on a stop (joints
        2/3) never goes above where it is measured or commanded, and is never raised; a rest joint already at rest
        is not moved; joint 4 starts from where it is measured.

        Stops at once, returning False (``close`` then damps), on a hardware fault from ``read`` (``link_lost``,
        ``tracking_error``, ``over_temperature``; the arm's or the gripper's, which then damps), on the arm not
        following (any joint more than ``EXIT_BLOCK_ERROR`` from its command for ``EXIT_BLOCK_S``: blocked, e.g. by
        a hand), or on a bus error (reported). An interrupt is raised (``close`` damps and leaves damping)."""
        hw = self.hw
        active = self._mode in ("hold", "track", "estop") and self.cmd is not None
        start = self.cmd.copy() if active else self.q.copy()
        for i in self._rest_idx:  # never from above where it is (a stop joint) / from where it is (others)
            start[i] = min(start[i], self.q[i]) if self._on_stop(i) else self.q[i]
        self.cmd = start.copy()  # the command at rest from here on: no velocity carried into the lowering
        self._w[:] = 0.0
        self._s_dot[:] = 0.0
        self._s_prev = None
        self._mode = "hold"
        goal = start.copy()
        for i in self._rest_idx:
            lo, hi = self._rest_band(i)
            if start[i] > hi or (start[i] < lo and not self._on_stop(i)):
                goal[i] = self._rest_q[i]  # a stop joint below its band: a wrong reading, not moved (at_rest False)
        dist = float(np.max(np.abs(goal - start)))
        if dist <= 0.0:
            if not self.at_rest():  # a rest joint reads further below its limit than the stops allow
                say(f"[b601_rs] WARNING: lowering on exit skipped: a rest joint reads below its stops "
                    f"({self._rest_report()}), not trusted; damping")
            return self.at_rest()
        reach = hw.exit_lower_speed * (hw.exit_lower_max_s - EXIT_SETTLE_S) / MIN_JERK_PEAK
        part = ""
        if dist > reach:  # at the peak speed the budget lowers this much: lower only part of the way
            goal = start + (goal - start) * (reach / dist)
            part = f", only {reach:.2f} rad of it: the arm stays lifted"
            dist = reach
        dur = max(MIN_JERK_PEAK * dist / hw.exit_lower_speed, 1.0)
        say(f"[b601_rs] lowering the arm onto its stops ({self._rest_report()}, {dur:.1f} s{part})", err=False)
        block_ticks = max(1, int(round(EXIT_BLOCK_S * hw.control_hz)))
        blocked = 0
        worst_share, worst_err, worst_joint = 0.0, 0.0, 0  # closest to its block limit (the detector's margin)
        t0 = self.clock()
        try:
            while True:
                now = self.clock()
                s = min((now - t0) / dur, 1.0)
                r = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)
                self.drive("track", start + (goal - start) * r, now, clip=False)
                self.sleep(self.period)
                fault = self.read(self.clock())
                self._damp_gripper_on_fault()
                if fault is not None or self.gripper_fault is not None:
                    what = (f"{fault} ({self.fault_detail})" if fault is not None else
                            f"{self.gripper_fault} ({self.gripper.fault_detail})")
                    say(f"[b601_rs] WARNING: lowering on exit stopped: {what}; damping")
                    return False
                err = np.abs(self.cmd - self.q)
                share = err / self._block_err  # 1.0: at its block limit
                worst = int(np.argmax(share))
                if share[worst] > worst_share:
                    worst_share, worst_err, worst_joint = float(share[worst]), float(err[worst]), worst
                blocked = blocked + 1 if share[worst] > 1.0 else 0
                if blocked >= block_ticks:
                    say(f"[b601_rs] WARNING: lowering on exit stopped: the arm does not follow "
                        f"({hw.motors[worst].joint} {err[worst]:.3f} rad from its command: blocked?); damping")
                    return False
                if s >= 1.0 and (self.at_rest() or self.clock() - t0 >= dur + EXIT_SETTLE_S):
                    say(f"[b601_rs] lowered in {self.clock() - t0:.1f} s ({self._rest_report()}; closest to its block "
                        f"limit: {hw.motors[worst_joint].joint} {worst_err:.3f} of {self._block_err[worst_joint]:.2f} "
                        f"rad)", err=False)
                    if not self.at_rest():
                        say(f"[b601_rs] WARNING: lowering on exit ended with the arm not at rest "
                            f"({self._rest_report()}); damping")
                    return self.at_rest()
        except Exception as e:  # noqa: BLE001 - a bus error (or any): stop lowering, damp (exit_damp reports its own)
            say(f"[b601_rs] WARNING: lowering on exit stopped by an error: {e!r}; damping")
            return False

    def exit_damp(self, max_s: float = 8.0, still_eps: float = 0.005, still_s: float = 0.5) -> bool:
        """Damp (kp 0) until every joint moved less than ``still_eps`` within ``still_s``, at most ``max_s``.
        Returns True once still; False if not seen still within ``max_s`` (a warning is printed; the damp frame
        stays on the motors).

        While ``read`` reports ``link_lost`` the reading is frozen (no fresh feedback) and says nothing about
        motion: stillness is not judged and the samples so far are dropped, so without feedback the arm is damped
        for the full ``max_s``; once the feedback is back, ``still_s`` of fresh samples are needed again.

        A bus error (an ``Exception`` from sending the damp frame or from reading) is handled the same way: the
        cycle's sample does not count (without the damp frame a still reading may be the motors holding), the
        samples so far are dropped and damping goes on until ``max_s``. The first error is reported once and kept
        in ``exit_error``; stillness is then judged from error-free fresh samples only.

        The arm's own faults do not change the damping; a gripper fault damps the gripper (``close``)."""
        t0 = self.clock()
        history = deque([(t0, self.q.copy())])
        while True:
            ok = self._exit_try(lambda: self.drive("damp", None, self.clock()))
            self.sleep(self.period)
            now = self.clock()
            fault = None
            try:
                fault = self.read(now)  # other faults do not matter here: damping is all that is left to do
                self._damp_gripper_on_fault()  # but a faulty gripper damps too (rule 2 of the README's "The gripper")
            except Exception as e:  # noqa: BLE001 - a bus error: as a missed reading
                ok = self._exit_failed(e)
            if not ok or fault == "link_lost":
                history.clear()
                if now - t0 >= max_s:
                    if ok:
                        say(f"[b601_rs] WARNING: no feedback for the {max_s:g} s of damping on exit; "
                            f"{self._left_damping()} — support the arm and cut the 48 V once it rests")
                    else:
                        say(f"[b601_rs] WARNING: bus error still at the end of the {max_s:g} s of damping on exit; "
                            "motors not disabled — support the arm and cut the 48 V once it rests")
                    return False
                continue
            history.append((now, self.q.copy()))
            while len(history) > 1 and history[1][0] <= now - still_s:
                history.popleft()
            if history[0][0] <= now - still_s and all(np.max(np.abs(q - self.q)) < still_eps for _, q in history):
                return True
            if now - t0 >= max_s:
                say(f"[b601_rs] WARNING: arm still sinking after {max_s:g} s; {self._left_damping()} — "
                    "support the arm and cut the 48 V once it rests")
                return False

    def _exit_try(self, send) -> bool:
        try:
            send()
            return True
        except Exception as e:  # noqa: BLE001 - a bus error while damping on exit
            return self._exit_failed(e)

    def _exit_failed(self, e: Exception) -> bool:
        """Note a bus error while damping on exit (reported once); returns False (the cycle does not count)."""
        if self.exit_error is None:
            self.exit_error = e
            say(f"[b601_rs] WARNING: bus error while damping on exit: {e!r}; damping goes on, stillness is judged "
                "again from error-free readings")
        return False

    # ---------------------------------------------------------------- commands
    def drive(self, kind: str, target: Optional[np.ndarray], now: float, clip: bool = True) -> None:
        """Send one cycle's command (see the module docstring). Without ``enable`` nothing is sent.

        ``clip=False`` (``exit_lower`` only): a ``track`` target is not clipped into the limits, so a joint resting
        on its hard stop below its lower limit is not raised to the limit; its command still never goes further
        outside a limit than it already is."""
        if kind not in KINDS:
            raise ValueError(f"drive: unknown kind {kind!r} (one of {KINDS})")
        dt = self.period if self._t_drive is None else min(max(now - self._t_drive, 0.0),
                                                           MAX_DT_PERIODS * self.period)
        self._t_drive = now
        if not self.enabled or kind == "none":
            return
        if kind == "damp":
            self._mode = "damp"
            self._send_damp()
            self._send_gripper(now)
            return
        q = self._checked(target, clip=kind == "track" and clip)
        if kind == "track":
            self._ff_on = True
        if self._ff_on:
            self._ff_level = min(1.0, self._ff_level + dt / FF_RAMP_S)
        if kind == "track":
            self._track(q, dt)
        else:
            self.cmd = q
            self._w[:] = 0.0
        self._mode = kind
        self._send_hold()
        self._send_gripper(now)

    def _checked(self, target, clip: bool) -> np.ndarray:
        q = np.asarray(target, dtype=float).reshape(-1)
        if q.shape != self.lower.shape:
            raise ValueError(f"target has {q.size} joints, expected {self.lower.size}")
        if not np.all(np.isfinite(q)):
            raise ValueError("target has a non-finite value")
        if not clip:
            return q
        tol = self.hw.limit_tolerance
        bad = [m.joint for m, v, lo, hi in zip(self.hw.motors, q, self.lower, self.upper)
               if not lo - tol <= v <= hi + tol]
        if bad:
            raise ValueError(f"target outside joint limits (+{tol} rad): {', '.join(bad)}")
        return np.clip(q, self.lower, self.upper)

    def _track(self, s: np.ndarray, dt: float) -> None:
        """Move ``cmd`` toward ``s``: velocity <= vmax, acceleration <= amax; ``s``'s own velocity fed forward."""
        if self._mode != "track" or self._s_prev is None:  # tracking starts: at rest, no target velocity yet
            self._w[:] = 0.0
            self._s_dot[:] = 0.0
            self._s_prev = s.copy()
        if dt <= 0.0:
            return
        raw = np.clip((s - self._s_prev) / dt, -self.vmax, self.vmax)
        self._s_dot = 0.5 * self._s_dot + 0.5 * raw
        self._s_prev = s.copy()
        e = s - self.cmd
        # the fastest speed that can still stop at s when braking by amax * dt per cycle (the discrete form of
        # sqrt(2 a e), which overshoots by up to 0.01 rad at 50 Hz), and no more than reaches s in this cycle
        a, ae = self.amax, np.abs(e)
        brake = 0.5 * (-a * dt + np.sqrt((a * dt) ** 2 + 8.0 * a * ae))
        approach = np.sign(e) * np.minimum(brake, ae / dt)
        w_des = np.clip(self._s_dot + approach, -self.vmax, self.vmax)
        self._w = self._w + np.clip(w_des - self._w, -self.amax * dt, self.amax * dt)
        nxt = self.cmd + self._w * dt
        # never further outside a limit than the command already is (it may start on a hard stop below one)
        lo, hi = np.minimum(self.lower, self.cmd), np.maximum(self.upper, self.cmd)
        clipped = (nxt < lo) | (nxt > hi)
        self._w[clipped] = 0.0
        self.cmd = np.clip(nxt, lo, hi)

    def _send_mit(self, i: int, joint: str, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        """One MIT frame to motor ``i``. The motor answers it with a status frame: the time taken just before is
        that answer's frame time (kept only if the frame went out)."""
        t = self.mono_ns()
        self.bus.send_mit(joint, pos, vel, kp, kd, tau)
        self._sent_ns[i] = t

    def _send_hold(self):
        tau = self._gravity_ff()
        for i, (m, c, t) in enumerate(zip(self.hw.motors, self.cmd, tau)):
            self._send_mit(i, m.joint, m.to_motor(c), 0.0, m.kp, m.kd, t)

    def _gravity_ff(self):
        """Gravity torque at the measured position, per motor (motor direction applied), clipped per motor, times
        the ramp share (0 until the feedforward is started, see the module docstring)."""
        if self.gravity is None:
            return np.zeros(len(self.hw.motors))
        g = np.asarray(self.gravity(self.q.copy()), dtype=float)
        return np.array([self._ff_level * m.direction * float(np.clip(gi, -m.max_gravity_torque,
                                                                       m.max_gravity_torque))
                         for m, gi in zip(self.hw.motors, g)])

    def _send_gripper(self, now: float) -> None:
        """The gripper's frame for its own setting (``GripperMotor.send``), if there is a gripper. The time taken
        just before is its answer's frame time (kept only if a frame went out)."""
        if self.gripper is not None:
            t = self.mono_ns()
            if self.gripper.send(now):
                self._g_sent_ns = t

    def _send_damp(self, with_gripper: bool = False):
        """The damp frame to every motor of the arm; ``with_gripper``: then the gripper's own frame (it does not
        damp with the arm). An interrupt (KeyboardInterrupt, SystemExit) in the middle does not leave the remaining
        motors on their hold or track frame: the interrupted frame is sent again, the rest follow, then the
        interrupt is raised."""
        sends = [partial(self._send_mit, i, m.joint, 0.0, 0.0, 0.0, m.kd * self.hw.damp_kd_scale, 0.0)
                 for i, m in enumerate(self.hw.motors)]
        if with_gripper and self.gripper is not None:
            sends.append(partial(self._send_gripper, self.clock()))
        pending = None
        for send in sends:
            try:
                send()
            except (KeyboardInterrupt, SystemExit) as e:
                pending = pending or e
                send()
        if pending is not None:
            raise pending
