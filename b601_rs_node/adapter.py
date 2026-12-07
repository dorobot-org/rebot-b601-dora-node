"""B601Adapter: the B601-RS as a setpoint-mode adapter of dora-moveit's arm controller contract (1.2: stamped outputs).

``SetpointAdapterCore`` (dora-moveit) decides; ``ArmController`` carries it out on the motors. The dora side (ports,
status cadence, truth log) is the node's. With a gripper (motor 7) the contract's end effector is a gripper:
dora-moveit's ``GripperCore`` decides, ``ArmController.gripper`` (a ``GripperMotor``) carries it out (below).

- One control cycle per ``tick(now)`` at most every ``(1 - CYCLE_SLACK) / control_hz`` (15 ms at 50 Hz): a faster tick (L1 ticks
  every 10 ms, the arm runs at 50 Hz) does not send more commands or move faster. Between cycles ``tick`` returns
  ``None`` and the node sends nothing.
- Each cycle: read the motors, give the core the measured position (velocity unknown: the motors' reported velocity is
  wrong in scale and sign), report a hardware fault to the core (latched), then send what the core says: ``track`` and
  ``hold`` as such; a contract ``estop`` holds the position measured when it came, with kp as configured and gravity
  feedforward once the first motion started it (controller; B1: the fastest stop for a lifted arm; damping would let
  it sink to its hard stops); a latch caused by a hardware fault (``link_lost``, ``over_temperature:<joint>``,
  ``tracking_error:<joint>``) damps instead (kp 0), because the measurement or the control is not to be trusted, until
  ``release``. A release while the last read still reported the fault latches again at once, inside ``on_release``
  (the status then shows the release ``done`` and the estop still set: never the estop cleared).
- A release of a held estop (not of a hardware fault) holds at the position measured then, but the motors keep the
  command they held the estop with (not stepped to the reading, which sits one holding error away: P7 A6) while the
  core holds that target and the two are within ``KEEP_MAX``, checked once, on the first cycle after the release.
  A setpoint, a stop, an estop, a lost upstream or a hardware fault ends it.
- Every valid setpoint is followed, the first one after start or release too, however far from the arm (contract
  item 3; L1's expiry and release scenarios send steps). Speed and acceleration stay within the description's
  (``ArmController.drive("track")``), and dora-moveit's executor starts every trajectory from the measured
  position. (An earlier rule refused a first setpoint more than 0.05 rad from the arm: it made L1's expiry check
  pass without the arm moving and failed its release check.)
- Read only (``enabled`` False): the state and status are reported as usual (``enabled: false``), setpoints go to
  the core, nothing is sent to the motors.

The gripper (``start_gripper()`` after ``arm.start``; without a gripper nothing below happens and ``arm_status`` has no
``end_effector``). ``on_end_effector`` gives the command to ``GripperCore`` (it refuses what is malformed, out of
range or sent while the estop is latched: ``end_effector_refused:<reason>``); ``on_stop`` / ``on_estop`` and a lost
upstream that is a stop for the arm end a ``moving`` command (``failed``: ``stopped`` / ``estop``) and the gripper
holds where it is, it never opens. Each control cycle, after the read (the fault and exit rules of the README's
"The gripper"):

1. a fault of joints 1-6 latches and damps the arm as above; the gripper's command ends as on an estop and the
   gripper keeps holding (kp > 0, it does not open);
2. a fault of the gripper itself (``link_lost``, ``over_temperature:gripper``, ``tracking_error:gripper``) latches the
   arm's estop with that reason (the arm damps), ends the gripper's command ``failed`` with that fault, and the
   gripper damps (kp 0: what it holds can fall) until a release. A release while the gripper's fault is still read
   latches again at once, as for the arm's; after the release the gripper holds where it is measured then;
3. otherwise ``GripperCore`` is given the measured opening and the gripper is set from its state: ``moving``: a move
   to the target (``GripperMotor.move``: ramped, its lead bounded); any other state: a fixed hold, chosen when the
   gripper enters that state and kept until a new command or a change of state (``GripperCore``'s own hold follows
   every measurement in ``idle`` and ``failed``: no stiffness against an outside push): ``idle`` at start: the
   opening measured at start; ``failed`` by anything that ends a move (a stop, an estop, an arm fault, a command
   refused while a move runs) and after the release of a gripper fault: the opening measured in the first cycle
   that sees it (the last move frame has been carried out by then: no step back open); these two are the reading
   itself, not clipped to [0, 1] (what is reported is), so jaws read past a calibrated end are held there and
   enabling, a stop or a release never moves the gripper; ``reached``: the target;
   ``blocked``: ``squeeze`` past the contact toward the target, never past the target, clipped to [0, 1]: a small
   holding force, not the full target's, so the stall current stays low. A command refused while the gripper is not
   moving (a malformed one, or any one during an estop: ``estop_latched``) keeps the hold it had: ``GripperCore``
   reports the refusal (``failed``), but the gripper does not let go of what it holds. The effort is the
   command's (``None``: the configured default).

Rule 4 (at exit the gripper is disabled only with the arm at rest) is ``ArmController.close``'s. ``exit_may_lower``
is False while a gripper fault is latched or read.

``fault_detail(fault)`` says in words what the hardware fault in ``arm_status.fault`` is: the detail of the reader that
read it (the arm's or the gripper's, both when both were read in the same cycle), so a gripper ``link_lost`` is told
apart from the arm's and an earlier fault's detail is never shown for a later one.
"""

import dataclasses
import math
import time
from typing import Callable, Optional, Tuple

import numpy as np

from dora_moveit.controller.adapter_core import UPSTREAM_PORTS, SetpointAdapterCore
from dora_moveit.controller.end_effector_core import GripperCore
from dora_moveit.controller.messages import (
    DEFAULTS,
    ArmStatus,
    ChainState,
    ContractDefaults,
    JointState,
    Setpoint,
    chain_spec,
)

CYCLE_SLACK = 0.25  # a tick up to this fraction of a period early still starts the next cycle (jitter)
KEEP_MAX = 0.05  # rad: after a release the held command is kept only this close to the core's hold target


def make_core(desc, defaults: ContractDefaults = DEFAULTS) -> SetpointAdapterCore:
    """The contract core for an arm description (limits from the description)."""
    lower = {c.name: np.array([j.lower for j in c.joints]) for c in desc.chains}
    upper = {c.name: np.array([j.upper for j in c.joints]) for c in desc.chains}
    return SetpointAdapterCore(chain_spec(desc), lower, upper, defaults)


def _state_key(ee) -> tuple:
    """A gripper's ``EndEffectorState`` without its measured position: what a fixed hold is kept for."""
    return ee.state, ee.target, ee.id, ee.fault


class B601Adapter:
    def __init__(self, arm, core: SetpointAdapterCore, chain: str, enabled: bool,
                 wall: Callable[[], float] = time.time):
        """``arm``: a started ``ArmController``; ``chain``: the description chain it drives (one chain);
        ``wall``: the clock of the message stamps (``now`` everywhere else is a monotonic clock)."""
        if chain not in core.spec:
            raise ValueError(f"chain {chain!r} is not in the description (chains: {sorted(core.spec)})")
        if len(core.spec[chain]) != len(arm.hw.motors):
            raise ValueError(f"chain {chain!r} has {len(core.spec[chain])} joints, the hardware {len(arm.hw.motors)}")
        self.arm, self.core, self.chain, self.enabled, self.wall = arm, core, chain, bool(enabled), wall
        self.names = core.spec[chain]
        self.period = 1.0 / arm.hw.control_hz
        self.gate = (1.0 - CYCLE_SLACK) * self.period  # a 20 ms tick 0-3 ms late is still every cycle
        self._last_cycle: Optional[float] = None
        self._hw_fault = False  # the current latch came from (or met) a hardware fault: damp
        # after a release of a held estop: (the core's hold target, the command the motors already hold); while the
        # core holds that target the motors keep their command (see _what_to_send)
        self._keep: Optional[list] = None
        self._read_fault: Optional[str] = None  # the hardware fault the last read reported (None: none)
        # (reason, detail) of the hardware fault last given to the core: the reason is the status's fault from then on
        # until the core clears it or another fault replaces it (see fault_detail)
        self._reported: Optional[Tuple[str, str]] = None
        self.gripper: Optional[GripperCore] = None  # the end effector's contract logic (start_gripper)
        self._gripper_read_fault: Optional[str] = None  # the gripper's fault the last read reported (None: none)
        self._gripper_damped = False  # a gripper fault latched the arm: the gripper damps until a release
        # the fixed hold of a non-moving gripper (module docstring, rule 3) and the GripperCore state it was fixed
        # for; None: fix a new one in the next cycle
        self._gripper_hold: Optional[float] = None
        self._gripper_key: Optional[tuple] = None
        # the newest status read time produced (never decreases): ``q_read_ns``; with a gripper ``gripper_read_ns``
        self._read_ns: Optional[int] = None
        self._read_unc = 0  # its uncertainty (ns)
        self._q_unc: Optional[int] = None  # the uncertainty of the ``q_read_ns`` the last ``tick`` returned

    def start_gripper(self) -> None:
        """The end effector, after ``arm.start``: ``GripperCore`` at the opening measured then, with the configured
        reached and stall bounds. Without a gripper (``arm.gripper`` None) nothing."""
        motor = self.arm.gripper
        if motor is None:
            return
        cfg = motor.cfg
        self.gripper = GripperCore(motor.opening, reached_tol=cfg.reached_tol, stall_eps=cfg.stall_eps,
                                   stall_s=cfg.stall_s)
        # idle at start: held at the reading itself (unclipped), as ArmController.enable holds it
        self._gripper_hold, self._gripper_key = motor.raw_opening, _state_key(self.gripper.status())

    # ------------------------------------------------------------ contract inputs

    def on_setpoint(self, sp: Setpoint, now: float) -> None:
        self.core.on_setpoint(sp, now)

    def refuse(self, reason: str, now: float) -> None:
        """A setpoint the node could not decode."""
        self.core.refuse(reason, now)

    def on_end_effector(self, value, now: float) -> None:
        """A gripper command as it arrived (``GripperCore`` decodes it, or refuses it); without a gripper nothing."""
        if self.gripper is None:
            return
        was_moving = self.gripper.status().state == "moving"
        self.gripper.on_command(value, now, latched=self.core.latched)
        ee = self.gripper.status()
        if ee.state == "failed" and not was_moving:
            # refused while not moving: GripperCore reports it, the motor keeps its hold (the target, the squeeze,
            # the earlier fixed hold; still unset: the next cycle fixes it as it would have)
            self._gripper_key = _state_key(ee)
        else:  # accepted, or refused while a move ran (that ends the move): the hold is chosen anew
            self._gripper_hold = None

    def on_stop(self, id: str, now: float) -> None:
        self._keep = None  # a stop holds where the arm is
        self.core.on_stop(id, now)
        if self.gripper is not None:
            self.gripper.on_stop(now)

    def on_estop(self, reason: str, now: float) -> None:
        self._keep = None
        self.core.on_estop(reason, now)
        if self.gripper is not None:
            self.gripper.on_estop(now)

    def on_release(self, id: str, now: float) -> None:
        was_latched = self.core.latched
        self.core.on_release(id, now)
        if not (was_latched and not self.core.latched):  # nothing released: changes nothing, the keep too
            return
        self._keep = None
        still = self._read_fault if self._read_fault is not None else self._gripper_read_fault
        if still is not None:  # the fault is still there: latch again before anyone sees it released
            self.core.on_fault(still, latch=True, now=now)
            self._reported = (still, self._read_detail())
            return
        # held (not damped, not after a hardware fault): keep holding there
        if not self._hw_fault and self.arm.mode in ("hold", "estop") and self.arm.cmd is not None:
            self._keep = [None, self.arm.cmd.copy()]
        self._hw_fault = False
        if self._gripper_damped:  # the next cycle holds the gripper where it is measured then
            self._gripper_damped, self._gripper_hold = False, None

    def exit_may_lower(self) -> bool:
        """On exit, may the arm be lowered under power (``ArmController.close(lower=True)``)? Only with nothing
        latched: after an estop the operator stopped the arm (it may be blocked), after a hardware fault (the
        arm's or the gripper's) the measurement or the control is not to be trusted; then the arm is only
        damped."""
        return (not self.core.latched and not self._hw_fault and self._read_fault is None
                and not self._gripper_damped and self._gripper_read_fault is None
                and self.arm.mode != "damp")  # damping: a hardware fault was just released, no hold yet

    def on_upstream_lost(self, port: str, now: float) -> None:
        self._keep = None
        self.core.on_upstream_lost(port, now)
        if self.gripper is not None and port in UPSTREAM_PORTS:  # a stop for the arm (core): for the gripper too
            self.gripper.on_stop(now)

    # ------------------------------------------------------------ control cycle

    @property
    def read_ns(self) -> Optional[int]:
        """The read time of the newest measurement the status is based on (the stamp of an ``arm_status``): the
        joints' (``q_read_ns``); with a gripper, when its opening (``end_effector.position``) was read
        (``ArmController.gripper_read_ns``). None before the first complete read."""
        return self._read_ns

    @property
    def read_uncertainty_ns(self) -> int:
        """The uncertainty of ``read_ns`` (0 before the first complete read)."""
        return self._read_unc

    @property
    def q_read_uncertainty_ns(self) -> Optional[int]:
        """The uncertainty of the ``q_read_ns`` the last ``tick`` returned (None with it)."""
        return self._q_unc

    def tick(self, now: float) -> Optional[Tuple[JointState, ArmStatus, Optional[int]]]:
        """One control cycle if it is due (else ``None``): read, update the core, drive. Returns the state, the
        status and ``q_read_ns`` (the stamp of the state: the oldest frame that makes up ``q``; None until every
        motor has answered); its uncertainty is ``q_read_uncertainty_ns``."""
        if self._last_cycle is not None and now - self._last_cycle < self.gate:
            return None
        self._last_cycle = now
        fault = self._read_fault = self.arm.read(now)
        gripper_fault = self._gripper_read_fault = self.arm.gripper_fault
        q = self.arm.q.copy()
        read_ns, self._q_unc = self.arm.q_read_ns, self.arm.q_read_uncertainty_ns
        if self.arm.gripper is None:
            status_ns, status_unc = read_ns, self._q_unc
        else:  # contract 1.2: with a gripper the status is stamped with when end_effector.position was read
            status_ns, status_unc = self.arm.gripper_read_ns, self.arm.gripper_read_uncertainty_ns
        if status_ns is not None and (self._read_ns is None or status_ns >= self._read_ns):
            self._read_ns, self._read_unc = status_ns, status_unc
        self.core.on_state({self.chain: q}, {self.chain: None}, now)
        if fault is not None:
            self._hw_fault, self._keep = True, None
            self.core.on_fault(fault, latch=True, now=now)
            if self.gripper is not None:  # rule 1: its command ends as on an estop, the gripper holds
                self.gripper.on_estop(now)
        if gripper_fault is not None:  # rule 2: the arm latches with the gripper's reason and damps, so does it
            self._hw_fault, self._keep = True, None
            self.core.on_fault(gripper_fault, latch=True, now=now)
            if not self._gripper_damped:  # once per latch: a command refused meanwhile keeps its refusal
                self._gripper_damped = True
                self.gripper.on_hardware_fault(gripper_fault, now)
        if fault is not None or gripper_fault is not None:  # the core's fault is the last one given: the gripper's
            self._reported = (gripper_fault if gripper_fault is not None else fault, self._read_detail())
        kind, target = self._what_to_send(now)
        self._set_gripper(now)
        self.arm.drive(kind, target, now)
        state = JointState(self.wall(), {self.chain: ChainState(self.names, tuple(float(x) for x in q), None)})
        return state, self.status(now), read_ns

    def _read_detail(self) -> str:
        """The last read's fault details in words: the arm's, the gripper's, or both (joined by ``"; "``)."""
        details = []
        if self._read_fault is not None:
            details.append(self.arm.fault_detail)
        if self._gripper_read_fault is not None:
            details.append(self.arm.gripper.fault_detail)
        return "; ".join(d for d in details if d)

    def fault_detail(self, fault: Optional[str]) -> Optional[str]:
        """What ``fault`` (an ``arm_status`` fault) is in words when it is the hardware fault last given to the core
        (e.g. ``"no feedback from gripper"``, ``"joint3 75.0 C (above 70.0 C)"``); None for anything else (none, a
        refused setpoint)."""
        if self._reported is not None and fault == self._reported[0]:
            return self._reported[1] or None
        return None

    def _what_to_send(self, now: float) -> Tuple[str, Optional[np.ndarray]]:
        cmd = self.core.command(now)
        if not self.enabled:
            return "none", None
        if self.core.latched and self._hw_fault:
            self._keep = None
            return "damp", None
        if cmd.target is None:  # nothing measured yet
            return "none", None
        target = np.asarray(cmd.target[self.chain], dtype=float)
        if self._keep is not None:
            # The core releases to a hold at the position measured then. The motors were already holding the arm
            # there, one holding error (gravity model) away from their command: stepping the command to the
            # reading would move the arm by that error (P7 A6: 0.0023 rad, the contract allows 0.002). Keep the
            # command while the core holds that target; anything else (a new command, a stop) ends it.
            if self._keep[0] is None:
                self._keep[0] = target
            if cmd.kind == "hold" and np.array_equal(target, self._keep[0]) and \
                    np.max(np.abs(self._keep[1] - target)) <= KEEP_MAX:
                return "hold", self._keep[1]
            self._keep = None
        return cmd.kind, target

    def _set_gripper(self, now: float) -> None:
        """Give ``GripperCore`` the measured opening, then set the gripper motor from its state (module docstring,
        rules 2 and 3: damp, move, or the fixed hold); ``arm.drive`` sends its frame. Read only: the motor is left
        unset (nothing is sent)."""
        core, motor = self.gripper, self.arm.gripper
        if core is None:
            return
        core.on_measure(motor.opening, now)
        if not self.enabled:
            return
        if self._gripper_damped:
            motor.damp()
            return
        ee = core.status()
        if ee.state == "moving":
            self._gripper_hold = None  # whatever ends the move fixes a new hold
            motor.move(ee.target, core.effort)
            return
        key = _state_key(ee)
        if self._gripper_hold is None or key != self._gripper_key:
            if ee.state == "reached":
                hold = ee.target
            elif ee.state == "blocked":  # rule 3: a squeeze past the contact toward the target, never past it
                contact = core.command()
                gap = ee.target - contact
                hold = min(max(contact + math.copysign(min(motor.cfg.squeeze, abs(gap)), gap), 0.0), 1.0)
            else:  # idle, failed: where it is measured now (unclipped: a reading outside [0, 1] is not moved)
                hold = motor.raw_opening
            self._gripper_hold, self._gripper_key = hold, key
        motor.hold(self._gripper_hold, core.effort)

    def status(self, now: float) -> ArmStatus:
        """The ``arm_status`` now, stamped with the wall clock; with a gripper it carries ``end_effector``."""
        s = self.core.status(now, mode="setpoint", enabled=self.enabled)
        ee = None if self.gripper is None else self.gripper.status()
        return dataclasses.replace(s, stamp=self.wall(), end_effector=ee)

    @property
    def max_temp_c(self) -> Optional[float]:
        return float(np.max(self.arm.temps)) if self.arm.temps.size else None

