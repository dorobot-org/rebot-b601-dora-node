"""The five dataflows, as dora-moveit's renderer builds them from the manifest (provides.flows): executor -> arm_gate
-> arm (arm controller contract v1); nothing reaches the arm except through the gate, no old joint_commands /
joint_positions ports, and every safety variable is written into the flow (the shell's cannot override it)."""

import sys

import pytest

from conftest import ARM, REPO
from dora_moveit.description.package import load_package
from dora_moveit.render.render import render_flow, request_from_preset

FLOWS = ["b601_rs_sim", "b601_rs_fake", "b601_rs_real", "b601_rs_real_full"]
REAL = ["b601_rs_real", "b601_rs_real_full"]
CORE = ("arm_gate", "planning_scene", "planner", "ik_solver", "trajectory_executor")
ARM_INPUTS = {"tick", "joint_setpoint", "stop", "estop", "release"}


def load(name, tmp_path):
    """The preset ``name`` rendered in memory (nothing is written): node id -> node."""
    packages = [load_package(REPO)]
    rendered = render_flow(packages, request_from_preset(packages, name), tmp_path / "ws", python=sys.executable)
    return {n["id"]: n for n in rendered.dataflow["nodes"]}


def env(node):
    return {k: str(v) for k, v in (node.get("env") or {}).items()}


def test_the_five_presets():
    assert set(load_package(REPO).flows) == set(FLOWS) | {"b601_rs_read"}


@pytest.mark.parametrize("name", FLOWS)
def test_arm_inputs_come_only_from_the_gate(name, tmp_path):
    arm = load(name, tmp_path)["arm"]
    inputs = arm["inputs"]
    assert set(inputs) == ARM_INPUTS
    assert inputs["tick"] == "dora/timer/millis/20"
    for port in ARM_INPUTS - {"tick"}:
        assert inputs[port] == f"arm_gate/{port}"
    assert {"arm_joint_state", "arm_status"} <= set(arm["outputs"])


@pytest.mark.parametrize("name", FLOWS)
def test_gate_between_executor_and_arm(name, tmp_path):
    nodes = load(name, tmp_path)
    for nid in CORE:  # dora-moveit's own nodes, run as modules: this package carries no copies of them
        assert nodes[nid]["path"] == sys.executable and nodes[nid]["args"] == f"-m dora_moveit.nodes.{nid}", nid
    gate = nodes["arm_gate"]
    assert gate["inputs"]["setpoint_in"] == "trajectory_executor/setpoint_out"
    for req in ("stop_request", "estop_request", "release_request"):
        assert gate["inputs"][req] == f"app/{req}"
    assert gate["inputs"]["arm_status"] == "arm/arm_status"
    assert gate["inputs"]["tick"] == "dora/timer/millis/50"
    assert env(gate)["ARM_GATE_MODE"] == "local"
    ex = nodes["trajectory_executor"]
    assert ex["inputs"]["tick"] == "dora/timer/millis/20"
    assert ex["inputs"]["arm_joint_state"] == "arm/arm_joint_state"
    assert ex["inputs"]["arm_status"] == "arm/arm_status"
    assert ex["inputs"]["halt"] == "arm_gate/halt"
    assert "setpoint_out" in ex["outputs"]
    assert env(ex)["ARM_CONTROLLER_MODE"] == "setpoint"
    assert nodes["planning_scene"]["inputs"]["tick"] == "dora/timer/millis/1000"
    assert env(nodes["planner"])["PLANNER_TYPE"] == "simple"
    app = nodes["app"]
    assert app["args"] == str(REPO / "apps" / "joint_moves.py")
    assert app["inputs"]["arm_joint_state"] == "arm/arm_joint_state"
    assert app["inputs"]["gate_status"] == "arm_gate/gate_status"
    assert {"stop_request", "estop_request", "release_request"} <= set(app["outputs"])
    assert env(app)["APP_PROBE"] == "0"  # the probe is never on by default, and written: the shell's cannot turn it on


@pytest.mark.parametrize("name", FLOWS)
def test_no_old_ports_into_core_nodes(name, tmp_path):
    nodes = load(name, tmp_path)
    for nid in CORE + ("app",):
        for port, src in (nodes[nid].get("inputs") or {}).items():
            src = src if isinstance(src, str) else src["source"]
            assert not src.endswith(("/joint_commands", "/joint_positions", "/joint_velocities")), (nid, port, src)
            assert port not in ("joint_commands", "joint_positions"), (nid, port)
        assert "joint_commands" not in (nodes[nid].get("outputs") or [])


@pytest.mark.parametrize("name", FLOWS + ["b601_rs_read"])
def test_every_node_reads_the_description(name, tmp_path):
    for nid, node in load(name, tmp_path).items():
        assert env(node).get("ROBOT_DESCRIPTION") == str(ARM), nid


def test_sim_is_dora_mujoco_in_contract_mode(tmp_path):
    arm = load("b601_rs_sim", tmp_path)["arm"]
    assert arm["path"] == sys.executable and arm["args"] == "-m dora_mujoco.main"
    assert env(arm)["SIM_INITIAL_POSE"] == "home" and env(arm)["MODEL_NAME"] == str(REPO / "build" / "b601_rs.xml")
    assert not any(k.startswith("B601_") for k in env(arm))


def test_fake_and_real_use_the_b601_node(tmp_path):
    flows = {"b601_rs_fake": "fake", "b601_rs_real": "motorbridge", "b601_rs_real_full": "motorbridge"}
    for name, bus in flows.items():
        arm = load(name, tmp_path)["arm"]
        assert arm["args"] == str(REPO / "nodes" / "b601_rs.py")
        assert env(arm)["B601_BUS"] == bus and env(arm)["B601_ENABLE"] == "1", name


@pytest.mark.parametrize("name", REAL)
def test_real_arm_arrival_tolerance(name, tmp_path):
    nodes = load(name, tmp_path)
    assert env(nodes["trajectory_executor"])["ARRIVAL_TOLERANCE"] == "0.04"
    assert env(nodes["app"])["APP_ARRIVAL_TOLERANCE"] == "0.04"


def test_app_scale(tmp_path):
    assert env(load("b601_rs_real", tmp_path)["app"])["APP_SCALE"] == "0.1"  # P3: small moves
    for name in ("b601_rs_real_full", "b601_rs_fake", "b601_rs_sim"):
        assert env(load(name, tmp_path)["app"])["APP_SCALE"] == "1.0", name


@pytest.mark.parametrize("name", ["b601_rs_fake", "b601_rs_sim"])
def test_fake_and_sim_use_the_contract_default_tolerance(name, tmp_path):
    nodes = load(name, tmp_path)
    assert env(nodes["trajectory_executor"])["ARRIVAL_TOLERANCE"] == "0.02"
    assert env(nodes["app"])["APP_ARRIVAL_TOLERANCE"] == "0.02"


def test_read_only_flow_never_powers_the_motors(tmp_path, monkeypatch):
    # bring-up P5: the contract node on the real arm, motors off. B601_ENABLE is written as "0" into the flow, so an
    # exported B601_ENABLE=1 in the shell cannot power the motors (the flow's env wins over the shell's), and the
    # renderer does not take it from the shell either
    monkeypatch.setenv("B601_ENABLE", "1")
    nodes = load("b601_rs_read", tmp_path)
    assert set(nodes) == {"arm", "app"}
    arm = nodes["arm"]
    assert arm["args"] == str(REPO / "nodes" / "b601_rs.py")
    assert env(arm)["B601_ENABLE"] == "0" and env(arm)["B601_BUS"] == "motorbridge"
    assert arm["inputs"] == {"tick": "dora/timer/millis/20"}  # nothing can send it a setpoint
    printer = nodes["app"]
    assert printer["args"] == str(REPO / "apps" / "print_state.py")
    assert printer["inputs"] == {"arm_joint_state": "arm/arm_joint_state", "arm_status": "arm/arm_status"}
    assert not printer.get("outputs")


def test_bus_and_enable_are_pinned():
    for name, adapter in load_package(REPO).adapters.items():
        if name != "b601_rs_sim":
            assert {"B601_BUS", "B601_ENABLE"} <= set(adapter.pinned) <= set(adapter.env), name
