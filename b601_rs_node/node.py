"""dora node: the B601-RS as a setpoint-mode adapter of dora-moveit's arm controller contract 1.2
(docs/ARM_CONTROLLER_CONTRACT.md in dora-moveit). It sits behind dora-moveit's safety gate ``arm_gate``.

Inputs:  tick (dora timer, the control cycle: 20 ms), joint_setpoint, stop, estop, release (contract messages from
         arm_gate)
Outputs: arm_joint_state (each control cycle: the measured positions by chain and joint name, velocity null: the
         motors' reported velocity is wrong in scale and sign), arm_status (at once when it changes, otherwise
         every STATUS_PERIOD_S)

What the arm does is decided by dora-moveit's ``SetpointAdapterCore`` and carried out by ``B601Adapter`` (see
``b601_rs_node.adapter``). Inputs that cannot be decoded never stop the node: a bad ``joint_setpoint`` is refused
(``setpoint_refused:format`` or ``:not_finite``), a bad ``stop`` stops (id ``malformed_stop``), a bad ``estop`` is an
estop (``malformed_estop``), a bad ``release`` is ignored with a message. The end of ``joint_setpoint`` or
``estop`` (``INPUT_CLOSED``, or the upstream node failed) is a stop with id ``upstream_lost:<port>``.

On dora's STOP (or when its inputs end) the node, if nothing is latched, lowers joints 2 and 3 under power onto
their stops (at most 6 s), then damps the arm until still (at most 8 s in all) and disables the motors only if
the arm is at rest on its stops; otherwise (not at rest, still sinking, a latch) it leaves them damping (kp 0),
not disabled. dora 1.1 sends SIGTERM
10 s after its STOP and SIGKILL 5 s later; a second Ctrl-C on ``dora run`` kills the node at once.

Environment:
  B601_ENABLE       "1" to power the motors; anything else reads only (default: read only)
  B601_BUS          "motorbridge" (default) or "fake" (an ideal arm, no hardware)
  B601_FAKE_START   fake arm only: its start pose, 6 comma-separated joint angles in rad (default: the
                    description's home); e.g. "0,-0.022,-0.022,0,0,0", the real arm's rest reading on its hard stops
  B601_HW_CONFIG    hardware config (default: config/b601_rs.hw.yaml in this repository)
  B601_GRAVITY      "0" to send no gravity feedforward (default: feedforward from arms/b601_rs.dynamics.xml)
  ROBOT_DESCRIPTION arm description (default: arms/b601_rs.arm.yaml in this repository)
  ARM_TRUTH_LOG     optional: the measured positions of every control cycle, for dora-moveit's L1 checks
"""

import dataclasses
import math
import os
import sys
import time
from pathlib import Path
from typing import Callable, Optional, Tuple

from b601_rs_node.adapter import B601Adapter, make_core
from b601_rs_node.bus import FakeBus, MotorBridgeBus
from b601_rs_node.console import say
from b601_rs_node.controller import EXIT_LINES, ArmController
from b601_rs_node.hwconfig import load_hw_config
from dora_moveit.controller.source_stamps import SourceStamper

REPO = Path(__file__).resolve().parents[1]
STATUS_PERIOD_S = 0.1  # unchanged arm_status is re-sent this often: the contract's longest gap is 0.2 s


def load_description(env=os.environ):
    from dora_moveit.description import arm

    return arm.load_arm_description(Path(env.get("ROBOT_DESCRIPTION", REPO / "arms" / "b601_rs.arm.yaml")))


def fake_start(value: Optional[str], n: int) -> Optional[Tuple[float, ...]]:
    """``B601_FAKE_START``: the fake arm's start pose, ``n`` comma-separated finite joint angles (rad); unset or
    empty: None (the description's ``home``)."""
    if not value or not value.strip():
        return None
    try:
        q = tuple(float(x) for x in value.split(","))
    except ValueError:
        raise ValueError(f"B601_FAKE_START={value!r}: expected {n} comma-separated numbers (rad)") from None
    if len(q) != n or not all(math.isfinite(x) for x in q):
        raise ValueError(f"B601_FAKE_START={value!r}: expected {n} comma-separated finite numbers (rad)")
    return q


def build_controller(env=os.environ, desc=None):
    """The hardware layer for ``env`` (bus, power, gravity), with the joint limits of ``desc`` (default: loaded
    from ``ROBOT_DESCRIPTION``). Returns ``(arm, enable)``."""
    hw = load_hw_config(Path(env.get("B601_HW_CONFIG", REPO / "config" / "b601_rs.hw.yaml")))
    desc = desc if desc is not None else load_description(env)
    joints = desc.chains[0].joints
    if tuple(j.name for j in joints) != hw.joints:
        raise RuntimeError(f"description joints {[j.name for j in joints]} != hardware joints {list(hw.joints)}")
    if env.get("B601_BUS", "motorbridge") == "fake":
        start = fake_start(env.get("B601_FAKE_START"), len(joints))
        bus = FakeBus(hw, start_joints=desc.chains[0].named_poses["home"] if start is None else start)
    else:
        if env.get("B601_FAKE_START"):
            print("[b601_rs] WARNING: B601_FAKE_START ignored: it sets the fake arm's start pose only "
                  "(B601_BUS=fake)", file=sys.stderr, flush=True)
        bus = MotorBridgeBus(hw)
    gravity = None
    if env.get("B601_GRAVITY", "1") != "0":
        from b601_rs_node.gravity import GravityModel

        gravity = GravityModel(REPO / "arms" / "b601_rs.dynamics.xml")
    arm = ArmController(bus, hw, [j.lower for j in joints], [j.upper for j in joints],
                        [j.velocity for j in joints], [j.acceleration for j in joints], gravity=gravity)
    return arm, env.get("B601_ENABLE") == "1"


class ContractPorts:
    """The contract's ports on a ``B601Adapter``: one dora event at a time, outputs through ``send_output``."""

    def __init__(self, adapter: B601Adapter, send_output: Callable, truth, clock: Callable[[], float] = time.monotonic,
                 wall: Callable[[], float] = time.time):
        self.adapter, self.send_output, self.truth = adapter, send_output, truth
        self.clock, self.wall = clock, wall
        # contract 1.2: one stamper per process; stamps are taken only for a message that is sent. With an injected
        # float clock the stamper's ns clock derives from it (deterministic tests)
        self.mono_ns: Callable[[], int] = (time.monotonic_ns if clock is time.monotonic
                                           else lambda: int(round(clock() * 1e9)))
        self.stamper = SourceStamper(mono_ns=self.mono_ns)
        self.start_ns = self.mono_ns()  # a status before the first complete read is stamped with this, no earlier
        self.last_status = None  # the last status sent, stamp 0
        self.last_status_t = -math.inf
        self._last_log = None

    def handle(self, event: dict) -> bool:
        """One dora event; ``False`` when the node should end (dora's STOP)."""
        from dora_moveit.controller.messages import ContractError, decode_estop, decode_request, decode_setpoint

        ad, now, kind = self.adapter, self.clock(), event["type"]
        if kind == "STOP":
            return False
        if kind == "INPUT":
            port, value = event["id"], event.get("value")
            if port == "tick":
                self.on_tick(now)
            elif port == "joint_setpoint":
                try:
                    sp = decode_setpoint(value)
                except Exception as exc:  # noqa: BLE001 - whatever arrives, the node refuses it and goes on
                    ad.refuse("not_finite" if isinstance(exc, ContractError) and "finite" in str(exc) else "format",
                              now)
                else:
                    ad.on_setpoint(sp, now)
            elif port == "stop":
                try:
                    id = decode_request(value)
                except Exception:  # noqa: BLE001 - a bad stop still stops
                    id = "malformed_stop"
                ad.on_stop(id, now)
            elif port == "estop":
                ad.on_estop(decode_estop(value), now)  # never raises: unreadable is "malformed_estop"
            elif port == "release":
                try:
                    id = decode_request(value)
                except Exception as exc:  # noqa: BLE001 - a bad release releases nothing
                    print(f"[b601_rs] release ignored: {exc}", flush=True)
                else:
                    ad.on_release(id, now)
        elif kind == "INPUT_CLOSED":
            ad.on_upstream_lost(event["id"], now)
        elif kind == "NODE_FAILED":
            for port in event.get("affected_input_ids") or []:
                ad.on_upstream_lost(port, now)
        self.send_status(now)
        return True

    def on_tick(self, now: float) -> None:
        from dora_moveit.controller.messages import encode

        out = self.adapter.tick(now)
        if out is None:  # between control cycles
            return
        state, _, read_ns = out
        if read_ns is None:  # not every motor has answered yet: q holds invented values, nothing is published
            return  # (the core got the update; statuses still go out, so a fault is visible)
        self.truth.write(state.stamp, {c: s.position for c, s in state.chains.items()})
        state = self.stamper.stamp_state(state, read_ns, self.adapter.q_read_uncertainty_ns)
        self.send_output("arm_joint_state", encode(state))

    def send_status(self, now: float) -> None:
        from dora_moveit.controller.messages import encode

        s = self.adapter.status(now)
        key = dataclasses.replace(s, stamp=0.0)
        if key != self.last_status or now - self.last_status_t >= STATUS_PERIOD_S - 1e-9:
            # the newest measurement's read time: a status sent between ticks never runs ahead of it
            read_ns = self.adapter.read_ns
            if read_ns is None:
                s = self.stamper.stamp_status(s, self.start_ns)
            else:
                s = self.stamper.stamp_status(s, read_ns, self.adapter.read_uncertainty_ns)
            self.send_output("arm_status", encode(s))
            if key != self.last_status:
                self._log(s)
            self.last_status, self.last_status_t = key, now

    def _log(self, s) -> None:
        temp = self.adapter.max_temp_c
        line = (f"enabled={s.enabled} estop={s.estop and (s.estop.reason, s.estop.state)} "
                f"stop={s.stop and (s.stop.id, s.stop.state)} release={s.release and (s.release.id, s.release.state)} "
                f"fault={s.fault}")
        if line != self._last_log:
            detail = self.adapter.arm.fault_detail if s.fault and s.estop else None
            print(f"[b601_rs] {line} max_temp_c={temp}" + (f" ({detail})" if detail else ""), flush=True)
            self._last_log = line

    def close(self) -> None:
        self.truth.close()


def _dora_node():  # pragma: no cover - needs the dora runtime
    from dora import Node

    return Node()


def main(node_factory=_dora_node, env=os.environ, clock=time.monotonic, wall=time.time):
    """Everything that can fail is built before the motors are switched on, and from the switch-on on, close()
    (lower the arm onto its stops if nothing is latched, damp until still, disable only at rest) always runs."""
    from dora_moveit.controller.truth import TruthLog

    desc = load_description(env)
    arm, enable = build_controller(env, desc)
    ports: Optional[ContractPorts] = None
    adapter: Optional[B601Adapter] = None
    ended = False  # the event loop ended normally (STOP or no more events), not by an exception or interrupt
    try:
        chain = desc.chains[0].name
        adapter = B601Adapter(arm, make_core(desc), chain, enable, wall=wall)
        truth = TruthLog(Path(env["ARM_TRUTH_LOG"]) if env.get("ARM_TRUTH_LOG") else None)
        node = node_factory()
        ports = ContractPorts(adapter, node.send_output, truth, clock, wall)
        if clock is not time.monotonic:  # a fake clock (tests): the frame times follow it too
            arm.mono_ns = ports.mono_ns
        arm.start(enable=enable)
        print(f"[b601_rs] arm controller contract 1.2, setpoint mode: {desc.name} chain {chain!r}, motors "
              f"{'ENABLED (holding)' if enable else 'NOT enabled (read only)'}", flush=True)
        for event in node:
            if not ports.handle(event):
                break
        ended = True
    finally:
        try:
            # if the motors were enabled: damp until still (at most 8 s), then disable; not still: leave damping
            # an exception or interrupt in the loop: the control is not to be trusted, damp only (no lowering)
            outcome = arm.close(lower=ended and adapter is not None and adapter.exit_may_lower())
        except BaseException:
            say("[b601_rs] ERROR: closing the arm failed: the motors may still be enabled (cut the 48 V)")
            raise
        finally:
            if ports is not None:
                ports.close()
        text, warn = EXIT_LINES[outcome]
        say(f"[b601_rs] {text}", err=warn)

if __name__ == "__main__":
    main()
