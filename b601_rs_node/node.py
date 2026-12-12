"""dora node: the B601-RS as a setpoint-mode adapter of dora-moveit's arm controller contract 1.2
(docs/ARM_CONTROLLER_CONTRACT.md in dora-moveit). It sits behind dora-moveit's safety gate ``arm_gate``.

Inputs:  tick (dora timer, the control cycle: 20 ms), joint_setpoint, stop, estop, release (contract messages from
         arm_gate), end_effector (a gripper command; with ``B601_GRIPPER=1``, otherwise ignored with one message)
Outputs: arm_joint_state (each control cycle: the measured positions by chain and joint name, velocity null: the
         motors' reported velocity is wrong in scale and sign), arm_status (at once when it changes, otherwise
         every STATUS_PERIOD_S; with the gripper it carries ``end_effector``, whose measured position alone is no
         change)

What the arm does is decided by dora-moveit's ``SetpointAdapterCore`` (the gripper's by its ``GripperCore``) and
carried out by ``B601Adapter`` (see ``b601_rs_node.adapter``). Inputs that cannot be decoded never stop the node: a
bad ``joint_setpoint`` is refused (``setpoint_refused:format`` or ``:not_finite``), a bad ``stop`` stops (id
``malformed_stop``), a bad ``estop`` is an estop (``malformed_estop``), a bad ``release`` is ignored with a message,
a bad ``end_effector`` is refused (``end_effector_refused:<reason>``). The end of ``joint_setpoint`` or ``estop``
(``INPUT_CLOSED``, or the upstream node failed) is a stop with id ``upstream_lost:<port>`` (for the gripper too).

On dora's STOP (or when its inputs end) the node, if nothing is latched, lowers joints 2 and 3 under power onto
their stops (at most 6 s), then damps the arm until still (at most 8 s in all) and disables the motors only if
the arm is at rest on its stops; otherwise (not at rest, still sinking, a latch) it leaves them damping (kp 0),
not disabled. The gripper keeps its hold through all of it (a move stops where it is; after its own fault it damps)
and is disabled with the others, only at rest (``ArmController.close``). dora 1.1 sends SIGTERM
10 s after its STOP and SIGKILL 5 s later; a second Ctrl-C on ``dora run`` kills the node at once.

Environment:
  B601_ENABLE       "1" to power the motors; anything else reads only (default: read only)
  B601_BUS          "motorbridge" (default), "rtos" (OK3588-C FreeRTOS CPU3 AMP CAN1 over SHM),
                    or "fake" (an ideal arm, no hardware)
  B601_RTOS_SHM     rtos bus only: AMP shared-memory device path (default: /dev/rk3588_amp_shm)
  B601_RTOS_WATCHDOG_MS
                    rtos bus only: FreeRTOS hard-RT damping watchdog timeout in ms (default: 100)
  B601_FAKE_START   fake arm only: its start pose, 6 comma-separated joint angles in rad (default: the
                    description's home); e.g. "0,-0.022,-0.022,0,0,0", the real arm's rest reading on its hard stops
  B601_GRIPPER      "1" to drive the gripper (motor 7, the hardware config's ``gripper`` section; on the real bus
                    only once ``gripper.calibrated`` is true, bring-up P9); anything else: no gripper (default)
  B601_FAKE_GRIPPER_OBJECT
                    fake gripper only: an opening in (0, 1) where an object stops it closing (default: none); the
                    fake gripper starts fully open (1.0)
  B601_HW_CONFIG    hardware config (default: config/b601_rs.hw.yaml in this repository)
  B601_GRAVITY      "0" to send no gravity feedforward (default: feedforward from arms/b601_rs.dynamics.xml)
  ROBOT_DESCRIPTION arm description (default: arms/b601_rs.arm.yaml in this repository)
  ARM_TRUTH_LOG     optional: the measured positions of every control cycle (with the gripper: its measured
                    opening too, ``end_effector``), for dora-moveit's L1 checks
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
from b601_rs_node.rtos_bus import RtosBus
from b601_rs_node.console import say
from b601_rs_node.controller import ArmController
from b601_rs_node.gripper import GRIPPER_START_TOL, GripperMotor
from b601_rs_node.hwconfig import load_hw_config
from dora_moveit.controller.source_stamps import SourceStamper

REPO = Path(__file__).resolve().parents[1]
STATUS_PERIOD_S = 0.1  # unchanged arm_status is re-sent this often: the contract's longest gap is 0.2 s
FAKE_GRIPPER_START = 1.0  # the fake gripper's opening at start: fully open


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


def fake_gripper_object(value: Optional[str]) -> Optional[float]:
    """``B601_FAKE_GRIPPER_OBJECT``: the opening in (0, 1) where an object stops the closing fake gripper; unset or
    empty: None (no object)."""
    if not value or not value.strip():
        return None
    try:
        opening = float(value)
    except ValueError:
        opening = math.nan
    if not 0.0 < opening < 1.0:  # NaN fails too
        raise ValueError(f"B601_FAKE_GRIPPER_OBJECT={value!r}: expected an opening in (0, 1) (1 fully open)")
    return opening


def _warn_ignored(name: str, what: str) -> None:
    print(f"[b601_rs] WARNING: {name} ignored: it sets {what}", file=sys.stderr, flush=True)


def build_controller(env=os.environ, desc=None, clock: Callable[[], float] = time.monotonic):
    """The hardware layer for ``env`` (bus, power, gravity, gripper), with the joint limits of ``desc`` (default:
    loaded from ``ROBOT_DESCRIPTION``); ``clock``: the node's monotonic clock. Returns ``(arm, enable)``.

    ``B601_GRIPPER=1`` needs the hardware config's ``gripper`` section (``ValueError``) and, on the real bus,
    ``gripper.calibrated`` true (``RuntimeError``): both checked before the bus is built (or opened). On the real
    bus the gripper also gets the enable's calibration check (``GRIPPER_START_TOL``, ``GripperMotor.check_start``)."""
    hw_path = Path(env.get("B601_HW_CONFIG", REPO / "config" / "b601_rs.hw.yaml"))
    hw = load_hw_config(hw_path)
    desc = desc if desc is not None else load_description(env)
    joints = desc.chains[0].joints
    if tuple(j.name for j in joints) != hw.joints:
        raise RuntimeError(f"description joints {[j.name for j in joints]} != hardware joints {list(hw.joints)}")
    bus_kind = env.get("B601_BUS", "motorbridge")
    fake = bus_kind == "fake"
    gripper = env.get("B601_GRIPPER") == "1"
    if gripper and hw.gripper is None:
        raise ValueError(f"B601_GRIPPER=1: the hardware config {hw_path} has no gripper section")
    if gripper and not fake and not hw.gripper.calibrated:
        raise RuntimeError(f"B601_GRIPPER=1 refused on the real bus: the gripper is not calibrated "
                           f"(gripper.calibrated: false in {hw_path}); bring-up step P9 calibrates it and sets "
                           f"calibrated: true")
    if env.get("B601_FAKE_GRIPPER_OBJECT") and not (fake and gripper):
        _warn_ignored("B601_FAKE_GRIPPER_OBJECT", "the fake gripper's object only (B601_BUS=fake, B601_GRIPPER=1)")
    if fake:
        start = fake_start(env.get("B601_FAKE_START"), len(joints))
        obj = fake_gripper_object(env.get("B601_FAKE_GRIPPER_OBJECT")) if gripper else None
        bus = FakeBus(hw, start_joints=desc.chains[0].named_poses["home"] if start is None else start,
                      gripper_start=FAKE_GRIPPER_START if gripper else None, gripper_object=obj)
    elif bus_kind == "rtos":
        if env.get("B601_FAKE_START"):
            _warn_ignored("B601_FAKE_START", "the fake arm's start pose only (B601_BUS=fake)")
        margin = hw.limit_tolerance + 0.1
        j_lims = []
        for m, j in zip(hw.motors, joints):
            a = m.to_motor(j.lower - margin)
            b = m.to_motor(j.upper + margin)
            j_lims.append((min(a, b), max(a, b)))
        bus = RtosBus(
            hw,
            gripper=gripper,
            shm_path=env.get("B601_RTOS_SHM", "/dev/rk3588_amp_shm"),
            watchdog_ms=int(env.get("B601_RTOS_WATCHDOG_MS", "100")),
            allow_motion=(env.get("B601_ENABLE") == "1"),
            joint_limits=j_lims,
        )
    else:
        if env.get("B601_FAKE_START"):
            _warn_ignored("B601_FAKE_START", "the fake arm's start pose only (B601_BUS=fake)")
        bus = MotorBridgeBus(hw, gripper=gripper)
    gravity = None
    if env.get("B601_GRAVITY", "1") != "0":
        from b601_rs_node.gravity import GravityModel

        gravity = GravityModel(REPO / "arms" / "b601_rs.dynamics.xml")
    grip = GripperMotor(bus, hw.gripper, hw.max_temperature_c, hw.stale_feedback_ticks, hw.tracking_breach_ticks,
                        period=1.0 / hw.control_hz,
                        start_tol=None if fake else GRIPPER_START_TOL) if gripper else None  # the enable's check
    arm = ArmController(bus, hw, [j.lower for j in joints], [j.upper for j in joints],
                        [j.velocity for j in joints], [j.acceleration for j in joints], gravity=gravity,
                        clock=clock, gripper=grip)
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
        self.last_status = None  # the last status sent, stamp 0 (and the gripper's position 0)
        self.last_status_t = -math.inf
        self._last_log = None
        self._ee_ignored = False  # an end_effector input without a gripper has been reported (once)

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
            elif port == "end_effector":
                if ad.gripper is not None:
                    ad.on_end_effector(value, now)  # GripperCore decodes it, or refuses it
                elif not self._ee_ignored:
                    print("[b601_rs] end_effector ignored: no gripper (B601_GRIPPER=1 drives motor 7); "
                          "further ones are ignored silently", flush=True)
                    self._ee_ignored = True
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
        gripper = self.adapter.arm.gripper
        self.truth.write(state.stamp, {c: s.position for c, s in state.chains.items()},
                         end_effector=None if gripper is None else gripper.opening)
        state = self.stamper.stamp_state(state, read_ns, self.adapter.q_read_uncertainty_ns)
        self.send_output("arm_joint_state", encode(state))

    def send_status(self, now: float) -> None:
        from dora_moveit.controller.messages import encode

        s = self.adapter.status(now)
        key = dataclasses.replace(s, stamp=0.0)
        if key.end_effector is not None:  # the gripper's measured position alone is no change: sent every period
            key = dataclasses.replace(key, end_effector=dataclasses.replace(key.end_effector, position=0.0))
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
        """One line when the status changes: the requests, the fault and what it is (the detail of whoever read
        it: the arm or the gripper), the joints' highest MOS temperature and, with a gripper, motor 7's."""
        gripper = self.adapter.arm.gripper
        temp = f"max_temp_c={self.adapter.max_temp_c}"
        if gripper is not None:
            temp += f" gripper_temp_c={gripper.temp_c}"
        line = (f"enabled={s.enabled} estop={s.estop and (s.estop.reason, s.estop.state)} "
                f"stop={s.stop and (s.stop.id, s.stop.state)} release={s.release and (s.release.id, s.release.state)} "
                f"fault={s.fault}")
        if line != self._last_log:
            detail = self.adapter.fault_detail(s.fault) if s.fault and s.estop else None
            print(f"[b601_rs] {line} {temp}" + (f" ({detail})" if detail else ""), flush=True)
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
    arm, enable = build_controller(env, desc, clock=clock)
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
        adapter.start_gripper()  # GripperCore at the opening arm.start measured
        gripper = "" if arm.gripper is None else f", gripper (motor {arm.gripper.cfg.can_id})"
        print(f"[b601_rs] arm controller contract 1.2, setpoint mode: {desc.name} chain {chain!r}{gripper}, motors "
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
        text, warn = arm.exit_line(outcome)  # with a gripper: what motor 7 is left doing too
        say(f"[b601_rs] {text}", err=warn)

if __name__ == "__main__":
    main()
