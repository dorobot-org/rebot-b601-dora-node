"""The four dataflows: executor -> arm_gate -> arm (arm controller contract v1); nothing reaches the arm except
through the gate, and no old joint_commands / joint_positions ports are left."""

from pathlib import Path

import pytest
import yaml

REPO = Path(__file__).resolve().parents[1]
FLOWS = ["b601_rs_sim.yml", "b601_rs_fake.yml", "b601_rs_real.yml", "b601_rs_real_full.yml"]
REAL = ["b601_rs_real.yml", "b601_rs_real_full.yml"]
CORE = ("arm_gate", "planning_scene", "planner", "ik_solver", "trajectory_executor", "app")
ARM_INPUTS = {"tick", "joint_setpoint", "stop", "estop", "release"}


def load(name):
    nodes = yaml.safe_load((REPO / "dataflows" / name).read_text())["nodes"]
    return {n["id"]: n for n in nodes}


def env(node):
    return {k: str(v) for k, v in (node.get("env") or {}).items()}


@pytest.mark.parametrize("name", FLOWS)
def test_arm_inputs_come_only_from_the_gate(name):
    arm = load(name)["arm"]
    inputs = arm["inputs"]
    assert set(inputs) == ARM_INPUTS
    assert inputs["tick"] == "dora/timer/millis/20"
    for port in ARM_INPUTS - {"tick"}:
        assert inputs[port] == f"arm_gate/{port}"
    assert {"arm_joint_state", "arm_status"} <= set(arm["outputs"])


@pytest.mark.parametrize("name", FLOWS)
def test_gate_between_executor_and_arm(name):
    nodes = load(name)
    gate = nodes["arm_gate"]
    assert gate["path"] == "../nodes/arm_gate.py"
    assert gate["inputs"]["setpoint_in"] == "trajectory_executor/setpoint_out"
    for req in ("stop_request", "estop_request", "release_request"):
        assert gate["inputs"][req] == f"app/{req}"
    assert gate["inputs"]["arm_status"] == "arm/arm_status"
    assert env(gate)["ARM_GATE_MODE"] == "local"
    ex = nodes["trajectory_executor"]
    assert ex["inputs"]["tick"] == "dora/timer/millis/20"
    assert ex["inputs"]["arm_joint_state"] == "arm/arm_joint_state"
    assert ex["inputs"]["arm_status"] == "arm/arm_status"
    assert ex["inputs"]["halt"] == "arm_gate/halt"
    assert "setpoint_out" in ex["outputs"]
    app = nodes["app"]
    assert app["inputs"]["arm_joint_state"] == "arm/arm_joint_state"
    assert app["inputs"]["gate_status"] == "arm_gate/gate_status"
    assert {"stop_request", "estop_request", "release_request"} <= set(app["outputs"])
    assert env(app).get("APP_PROBE", "0") != "1"  # the probe is never on by default


@pytest.mark.parametrize("name", FLOWS)
def test_no_old_ports_into_core_nodes(name):
    nodes = load(name)
    for nid in CORE:
        for port, src in (nodes[nid].get("inputs") or {}).items():
            src = src if isinstance(src, str) else src["source"]
            assert not src.endswith(("/joint_commands", "/joint_positions", "/joint_velocities")), (nid, port, src)
            assert port not in ("joint_commands", "joint_positions"), (nid, port)
        assert "joint_commands" not in (nodes[nid].get("outputs") or [])


@pytest.mark.parametrize("name", FLOWS)
def test_every_node_reads_the_description(name):
    for nid, node in load(name).items():
        assert env(node).get("ROBOT_DESCRIPTION") == "../arms/b601_rs.arm.yaml", nid


def test_sim_is_dora_mujoco_in_contract_mode():
    arm = load("b601_rs_sim.yml")["arm"]
    assert arm["path"] == "../nodes/mujoco_sim.py"
    assert env(arm)["SIM_INITIAL_POSE"] == "home" and env(arm)["MODEL_NAME"] == "../build/b601_rs.xml"


def test_fake_and_real_use_the_b601_node():
    assert env(load("b601_rs_fake.yml")["arm"])["B601_BUS"] == "fake"
    for name in REAL:
        assert env(load(name)["arm"])["B601_BUS"] == "motorbridge"


@pytest.mark.parametrize("name", REAL)
def test_real_arm_arrival_tolerance(name):
    nodes = load(name)
    assert env(nodes["trajectory_executor"])["ARRIVAL_TOLERANCE"] == "0.04"
    assert env(nodes["app"])["APP_ARRIVAL_TOLERANCE"] == "0.04"


def test_arm_gate_node_is_the_core_gate():
    text = (REPO / "nodes" / "arm_gate.py").read_text()
    assert "from dora_moveit.safety.arm_gate import main" in text


def test_read_only_flow_never_powers_the_motors():
    # bring-up P5: the contract node on the real arm, motors off. B601_ENABLE is set to "0" in the flow, so an
    # exported B601_ENABLE=1 in the shell cannot power the motors (the flow's env wins over the shell's)
    nodes = load("b601_rs_read.yml")
    assert set(nodes) == {"arm", "print_state"}
    arm = nodes["arm"]
    assert arm["path"] == "../nodes/b601_rs.py"
    assert env(arm)["B601_ENABLE"] == "0" and env(arm)["B601_BUS"] == "motorbridge"
    assert env(arm)["ROBOT_DESCRIPTION"] == "../arms/b601_rs.arm.yaml"
    assert arm["inputs"] == {"tick": "dora/timer/millis/20"}  # nothing can send it a setpoint
    printer = nodes["print_state"]
    assert printer["path"] == "../apps/print_state.py"
    assert printer["inputs"] == {"arm_joint_state": "arm/arm_joint_state", "arm_status": "arm/arm_status"}
