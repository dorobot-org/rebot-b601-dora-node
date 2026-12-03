"""B601Adapter: the B601-RS as a setpoint-mode adapter of dora-moveit's arm controller contract 1.0.

``SetpointAdapterCore`` (dora-moveit) decides; ``ArmController`` carries it out on the motors. The dora side (ports,
status cadence, truth log) is the node's.

- One control cycle per ``tick(now)`` at most every ``(1 - CYCLE_SLACK) / control_hz`` (15 ms at 50 Hz): a faster tick (L1 ticks
  every 10 ms, the arm runs at 50 Hz) does not send more commands or move faster. Between cycles ``tick`` returns
  ``None`` and the node sends nothing.
- Each cycle: read the motors, give the core the measured position (velocity unknown: the motors' reported
  velocity is wrong in scale and sign), report a hardware fault to the core (latched), then send what the core
  says: ``track`` and ``hold`` as such; a contract ``estop`` holds the position measured when it came, with kp as
  configured and gravity feedforward (B1: the fastest stop for a lifted arm; damping would let it sink to its hard
  stops); a latch caused by a hardware fault (``link_lost``, ``over_temperature:<joint>``,
  ``tracking_error:<joint>``) damps instead (kp 0), because the measurement or the control is not to be trusted,
  until ``release``. A release while the last read still reported the fault latches again at once, inside
  ``on_release`` (the status then shows the release ``done`` and the estop still set: never the estop cleared).
- The first setpoint after start, and after a release that cleared a latch, must be within
  ``FIRST_SETPOINT_TOLERANCE`` of the measured position on every joint, else it is refused
  (``setpoint_refused:far_from_measured``) and the arm keeps holding; later setpoints are not checked this way.
  (dora-moveit's executor may send its first pose wherever the arm is.)
- Read only (``enabled`` False): the state and status are reported as usual (``enabled: false``), setpoints go to
  the core, nothing is sent to the motors.
"""

import dataclasses
import time
from typing import Callable, Optional, Tuple

import numpy as np

from dora_moveit.controller.adapter_core import REFUSED_PREFIX, SetpointAdapterCore
from dora_moveit.controller.messages import (
    DEFAULTS,
    ArmStatus,
    ChainState,
    ContractDefaults,
    ContractError,
    JointState,
    Setpoint,
    chain_spec,
    order_by_description,
)

CYCLE_SLACK = 0.25  # a tick up to this fraction of a period early still starts the next cycle (jitter)
FIRST_SETPOINT_TOLERANCE = 0.05  # rad
FAR_FROM_MEASURED = "far_from_measured"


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
        self._read_fault: Optional[str] = None  # the hardware fault the last read reported (None: none)
        self._first = True  # the next followed setpoint is the first since start or release

    # ------------------------------------------------------------ contract inputs

    def on_setpoint(self, sp: Setpoint, now: float) -> None:
        if self._first and not self.core.latched:
            try:
                q = order_by_description(sp.chains, self.core.spec)[self.chain]
            except ContractError:
                q = None  # the core refuses it by name
            if q is not None and np.all(np.isfinite(q)) and \
                    float(np.max(np.abs(q - self.arm.q))) > FIRST_SETPOINT_TOLERANCE:
                self.core.refuse(FAR_FROM_MEASURED, now)
                return
        latched = self.core.latched
        self.core.on_setpoint(sp, now)
        fault = self.core.status(now).fault
        if not latched and not (fault or "").startswith(REFUSED_PREFIX):  # followed: neither dropped nor refused
            self._first = False

    def refuse(self, reason: str, now: float) -> None:
        """A setpoint the node could not decode."""
        self.core.refuse(reason, now)

    def on_stop(self, id: str, now: float) -> None:
        self.core.on_stop(id, now)

    def on_estop(self, reason: str, now: float) -> None:
        self.core.on_estop(reason, now)

    def on_release(self, id: str, now: float) -> None:
        was_latched = self.core.latched
        self.core.on_release(id, now)
        if not (was_latched and not self.core.latched):
            return
        self._first = True
        if self._read_fault is not None:  # the fault is still there: latch again before anyone sees it released
            self.core.on_fault(self._read_fault, latch=True, now=now)
            return
        self._hw_fault = False

    def on_upstream_lost(self, port: str, now: float) -> None:
        self.core.on_upstream_lost(port, now)

    # ------------------------------------------------------------ control cycle

    def tick(self, now: float) -> Optional[Tuple[JointState, ArmStatus]]:
        """One control cycle if it is due (else ``None``): read, update the core, drive. Returns the state and
        status to send."""
        if self._last_cycle is not None and now - self._last_cycle < self.gate:
            return None
        self._last_cycle = now
        fault = self._read_fault = self.arm.read(now)
        q = self.arm.q.copy()
        self.core.on_state({self.chain: q}, {self.chain: None}, now)
        if fault is not None:
            self._hw_fault = True
            self.core.on_fault(fault, latch=True, now=now)
        kind, target = self._what_to_send(now)
        self.arm.drive(kind, target, now)
        state = JointState(self.wall(), {self.chain: ChainState(self.names, tuple(float(x) for x in q), None)})
        return state, self.status(now)

    def _what_to_send(self, now: float) -> Tuple[str, Optional[np.ndarray]]:
        cmd = self.core.command(now)
        if not self.enabled:
            return "none", None
        if self.core.latched and self._hw_fault:
            return "damp", None
        if cmd.target is None:  # nothing measured yet
            return "none", None
        return cmd.kind, np.asarray(cmd.target[self.chain], dtype=float)

    def status(self, now: float) -> ArmStatus:
        """The ``arm_status`` now, stamped with the wall clock."""
        return dataclasses.replace(self.core.status(now, mode="setpoint", enabled=self.enabled), stamp=self.wall())

    @property
    def max_temp_c(self) -> Optional[float]:
        return float(np.max(self.arm.temps)) if self.arm.temps.size else None

