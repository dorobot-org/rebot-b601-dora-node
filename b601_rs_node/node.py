"""dora node: the B601-RS as dora-moveit's robot (in place of mujoco_sim).

INTERIM (contract v1, Task 2 of the migration): the ports below are still the old ones; behind them the arm is
driven by the contract adapter (``b601_rs_node.adapter``) through ``LegacyPorts``. Task 3 replaces these ports with
the contract's (tick, joint_setpoint, stop, estop, release -> arm_joint_state, arm_status).

Inputs:  tick (dora timer, the control rate), joint_commands (float32[6], rad, from the trajectory executor),
         estop (any value: latch), release (any value: clear the latch, hold where the arm is)
Outputs: joint_positions, joint_velocities (float32[6], the arm's joints only, in description order),
         arm_status (uint8[] JSON {enabled, estop, fault, max_temp_c}, when it changes)

Environment:
  B601_ENABLE      "1" to power the motors; anything else reads only (default: read only)
  B601_BUS         "motorbridge" (default) or "fake" (an ideal arm, no hardware)
  B601_HW_CONFIG   hardware config (default: config/b601_rs.hw.yaml in this repository)
  B601_GRAVITY     "0" to send no gravity feedforward (default: feedforward from arms/b601_rs.dynamics.xml)
  ROBOT_DESCRIPTION arm description (default: arms/b601_rs.arm.yaml in this repository)
"""

import json
import os
import time
from pathlib import Path

import numpy as np

from b601_rs_node.adapter import B601Adapter, make_core
from b601_rs_node.bus import FakeBus, MotorBridgeBus
from b601_rs_node.controller import ArmController
from b601_rs_node.hwconfig import load_hw_config

REPO = Path(__file__).resolve().parents[1]


def build_controller(env=os.environ):
    from dora_moveit.description.arm import load_arm_description

    hw = load_hw_config(Path(env.get("B601_HW_CONFIG", REPO / "config" / "b601_rs.hw.yaml")))
    desc = load_arm_description(Path(env.get("ROBOT_DESCRIPTION", REPO / "arms" / "b601_rs.arm.yaml")))
    joints = desc.chains[0].joints
    if tuple(j.name for j in joints) != hw.joints:
        raise RuntimeError(f"description joints {[j.name for j in joints]} != hardware joints {list(hw.joints)}")
    if env.get("B601_BUS", "motorbridge") == "fake":
        bus = FakeBus(hw, start_joints=desc.chains[0].named_poses["home"])
    else:
        bus = MotorBridgeBus(hw)
    gravity = None
    if env.get("B601_GRAVITY", "1") != "0":
        from b601_rs_node.gravity import GravityModel

        gravity = GravityModel(REPO / "arms" / "b601_rs.dynamics.xml")
    arm = ArmController(bus, hw, [j.lower for j in joints], [j.upper for j in joints],
                        [j.velocity for j in joints], [j.acceleration for j in joints], gravity=gravity)
    return arm, env.get("B601_ENABLE") == "1"


class LegacyPorts:
    """The node's old ports on the contract adapter (until Task 3): ``joint_commands`` (positions in description
    order) become setpoints with the longest lifetime the contract allows; ``tick`` returns None between control
    cycles, else (positions, velocities as the motors report them, the old status dict)."""

    def __init__(self, arm, enable: bool, env=os.environ):
        from dora_moveit.controller.messages import SETPOINT_EXPIRY_MAX_S
        from dora_moveit.description.arm import load_arm_description

        desc = load_arm_description(Path(env.get("ROBOT_DESCRIPTION", REPO / "arms" / "b601_rs.arm.yaml")))
        self.chain = desc.chains[0].name
        self.adapter = B601Adapter(arm, make_core(desc), self.chain, enable)
        self.names = self.adapter.names
        self.expires_in = SETPOINT_EXPIRY_MAX_S
        self.seq = 0

    def joint_commands(self, values, now: float) -> None:
        from dora_moveit.controller.messages import ChainTarget, Setpoint

        self.seq += 1
        q = tuple(float(x) for x in np.asarray(values, dtype=float).reshape(-1))
        self.adapter.on_setpoint(Setpoint(self.seq, self.expires_in, {self.chain: ChainTarget(self.names, q)}), now)

    def estop(self, now: float) -> None:
        self.adapter.on_estop("estop input", now)

    def release(self, now: float) -> None:
        self.adapter.on_release(f"release-{now:.3f}", now)

    def status(self, now: float) -> dict:
        s = self.adapter.status(now)
        return {"enabled": s.enabled, "estop": s.estop is not None, "fault": s.fault,
                "max_temp_c": self.adapter.max_temp_c}

    def tick(self, now: float):
        out = self.adapter.tick(now)
        if out is None:
            return None
        js, _ = out
        q = np.array(js.chains[self.chain].position)
        return q, self.adapter.arm.qd.copy(), self.status(now)


def _dora_node():  # pragma: no cover - needs the dora runtime
    from dora import Node

    return Node()


def main(node_factory=_dora_node):
    """Everything that can fail is built before the motors are switched on, and from the switch-on on, close()
    (damp until still, then disable) always runs."""
    import pyarrow as pa

    arm, enable = build_controller()
    try:
        ports = LegacyPorts(arm, enable)
        node = node_factory()
        arm.start(enable=enable)
        print(f"[b601_rs] started, motors {'ENABLED (holding)' if enable else 'NOT enabled (read only)'}",
              flush=True)
        last_status = None
        for event in node:  # pragma: no cover - needs the dora runtime
            if event["type"] == "STOP":
                break
            if event["type"] != "INPUT":
                continue
            eid, now = event["id"], time.monotonic()
            if eid == "joint_commands":
                ports.joint_commands(event["value"].to_numpy(), now)
            elif eid == "estop":
                ports.estop(now)
            elif eid == "release":
                ports.release(now)
            elif eid == "tick":
                out = ports.tick(now)
                if out is not None:
                    q, qd, _ = out
                    node.send_output("joint_positions", pa.array(q.astype(np.float32)))
                    node.send_output("joint_velocities", pa.array(qd.astype(np.float32)))
            status = ports.status(now)
            # report on any change of enabled / estop / fault, and on 5 C steps of the temperature
            key = {**status, "max_temp_c": None if status["max_temp_c"] is None else int(status["max_temp_c"] // 5)}
            if key != last_status:
                print(f"[b601_rs] {status}", flush=True)
                node.send_output("arm_status", pa.array(list(json.dumps(status).encode()), type=pa.uint8()))
                last_status = key
    finally:
        arm.close()  # damps until still (at most 8 s), then disables; only disables if never enabled
        print("[b601_rs] motors disabled", flush=True)


if __name__ == "__main__":
    main()
