"""B601Adapter: the B601-RS as a setpoint-mode adapter of dora-moveit's arm controller contract (1.2: stamped outputs).

``SetpointAdapterCore`` (dora-moveit) decides; ``ArmController`` carries it out on the motors. The dora side (ports,
status cadence, truth log) is the node's.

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
"""

import dataclasses
import time
from typing import Callable, Optional, Tuple

import numpy as np

from dora_moveit.controller.adapter_core import SetpointAdapterCore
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
        self._read_ns: Optional[int] = None  # the newest ``q_read_ns`` produced (never decreases)
        self._read_unc = 0  # its uncertainty (ns)
        self._q_unc: Optional[int] = None  # the uncertainty of the ``q_read_ns`` the last ``tick`` returned

    # ------------------------------------------------------------ contract inputs

    def on_setpoint(self, sp: Setpoint, now: float) -> None:
        self.core.on_setpoint(sp, now)

    def refuse(self, reason: str, now: float) -> None:
        """A setpoint the node could not decode."""
        self.core.refuse(reason, now)

    def on_stop(self, id: str, now: float) -> None:
        self._keep = None  # a stop holds where the arm is
        self.core.on_stop(id, now)

    def on_estop(self, reason: str, now: float) -> None:
        self._keep = None
        self.core.on_estop(reason, now)

    def on_release(self, id: str, now: float) -> None:
        was_latched = self.core.latched
        self.core.on_release(id, now)
        if not (was_latched and not self.core.latched):  # nothing released: changes nothing, the keep too
            return
        self._keep = None
        if self._read_fault is not None:  # the fault is still there: latch again before anyone sees it released
            self.core.on_fault(self._read_fault, latch=True, now=now)
            return
        # held (not damped, not after a hardware fault): keep holding there
        if not self._hw_fault and self.arm.mode in ("hold", "estop") and self.arm.cmd is not None:
            self._keep = [None, self.arm.cmd.copy()]
        self._hw_fault = False

    def exit_may_lower(self) -> bool:
        """On exit, may the arm be lowered under power (``ArmController.close(lower=True)``)? Only with nothing
        latched: after an estop the operator stopped the arm (it may be blocked), after a hardware fault the
        measurement or the control is not to be trusted; then the arm is only damped."""
        return (not self.core.latched and not self._hw_fault and self._read_fault is None
                and self.arm.mode != "damp")  # damping: a hardware fault was just released, no hold yet

    def on_upstream_lost(self, port: str, now: float) -> None:
        self._keep = None
        self.core.on_upstream_lost(port, now)

    # ------------------------------------------------------------ control cycle

    @property
    def read_ns(self) -> Optional[int]:
        """The read time of the newest measurement (the stamp of an ``arm_status``); None before the first
        complete read."""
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
        q = self.arm.q.copy()
        read_ns, self._q_unc = self.arm.q_read_ns, self.arm.q_read_uncertainty_ns
        if read_ns is not None and (self._read_ns is None or read_ns >= self._read_ns):
            self._read_ns, self._read_unc = read_ns, self._q_unc
        self.core.on_state({self.chain: q}, {self.chain: None}, now)
        if fault is not None:
            self._hw_fault, self._keep = True, None
            self.core.on_fault(fault, latch=True, now=now)
        kind, target = self._what_to_send(now)
        self.arm.drive(kind, target, now)
        state = JointState(self.wall(), {self.chain: ChainState(self.names, tuple(float(x) for x in q), None)})
        return state, self.status(now), read_ns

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

    def status(self, now: float) -> ArmStatus:
        """The ``arm_status`` now, stamped with the wall clock."""
        return dataclasses.replace(self.core.status(now, mode="setpoint", enabled=self.enabled), stamp=self.wall())

    @property
    def max_temp_c(self) -> Optional[float]:
        return float(np.max(self.arm.temps)) if self.arm.temps.size else None

