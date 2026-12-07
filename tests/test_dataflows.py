"""The five dataflows, as dora-moveit's renderer builds them from the manifest (provides.flows): executor -> arm_gate
-> arm (arm controller contract v1); nothing reaches the arm except through the gate, no old joint_commands /
joint_positions ports, and every safety variable is written into the flow (the shell's cannot override it)."""

import dataclasses
import sys
from pathlib import Path

import pytest

from conftest import ARM, REPO
from dora_moveit.description.package import BUILTIN_PACKAGES, load_package
from dora_moveit.render.render import FlowRequest, render_flow, request_from_preset

FLOWS = ["b601_rs_sim", "b601_rs_fake", "b601_rs_real", "b601_rs_real_full"]
REAL = ["b601_rs_real", "b601_rs_real_full"]
CORE = ("arm_gate", "planning_scene", "planner", "ik_solver", "trajectory_executor")
ARM_INPUTS = {"tick", "joint_setpoint", "stop", "estop", "release"}


def arm_stream(port):
    """How the core renders an app's input from the arm's ``port`` (since dora-moveit aaa8af1): a queue of 100, as
    arm-exec/2 seq-checks these streams and dora's default queue of 10 would drop messages, read as gaps."""
    return {"source": f"arm/{port}", "queue_size": 100}


def load(name, tmp_path, set=None):
    """The preset ``name`` rendered in memory (nothing is written): node id -> node. ``set``: merged with the
    preset's own ``set``, as ``render.py --flow NAME --set K=V`` does."""
    packages = [load_package(REPO)]
    req = request_from_preset(packages, name)
    if set:
        req = dataclasses.replace(req, set={**req.set, **set})
    rendered = render_flow(packages, req, tmp_path / "ws", python=sys.executable)
    return {n["id"]: n for n in rendered.dataflow["nodes"]}


def env(node):
    return {k: str(v) for k, v in (node.get("env") or {}).items()}


def test_the_five_presets():
    assert set(load_package(REPO).flows) == set(FLOWS) | {"b601_rs_read"}


@pytest.mark.parametrize("name", FLOWS)
def test_arm_inputs_come_only_from_the_gate(name, tmp_path):
    arm = load(name, tmp_path)["arm"]
    inputs = arm["inputs"]
    # the gripper on this node's flows (fake, and real since P9); b601_rs_sim is dora-mujoco, without one
    assert set(inputs) == ARM_INPUTS | ({"end_effector"} if name != "b601_rs_sim" else set())
    assert inputs["tick"] == "dora/timer/millis/20"
    for port in set(inputs) - {"tick"}:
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
    assert app["inputs"]["arm_joint_state"] == arm_stream("arm_joint_state")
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
    assert printer["inputs"] == {"arm_joint_state": arm_stream("arm_joint_state"),
                                 "arm_status": arm_stream("arm_status")}
    assert not printer.get("outputs")


def test_bus_and_enable_are_pinned():
    for name, adapter in load_package(REPO).adapters.items():
        if name != "b601_rs_sim":
            assert {"B601_BUS", "B601_ENABLE"} <= set(adapter.pinned) <= set(adapter.env), name


def test_gripper_wired_on_the_fake_and_the_real_arm(tmp_path):
    # the fake and (since bring-up P9) the real adapter declare end_effector: {kind: gripper}: the real and real-full
    # flows drive it too; the read flow (B601_GRIPPER=0, motors off) has no end_effector input; b601_rs_sim is
    # dora-mujoco, not this node
    for name in ["b601_rs_fake"] + REAL:
        assert load(name, tmp_path)["arm"]["inputs"]["end_effector"] == "arm_gate/end_effector", name
    assert "end_effector" not in load("b601_rs_read", tmp_path)["arm"]["inputs"]


@pytest.mark.parametrize("name,value", [("b601_rs_fake", "1"), ("b601_rs_real", "1"), ("b601_rs_real_full", "1"),
                                        ("b601_rs_read", "0")])
def test_gripper_env_pinned(name, value, tmp_path, monkeypatch):
    # written into the flow, so whatever the shell exports cannot turn the gripper on (or off)
    monkeypatch.setenv("B601_GRIPPER", "0" if value == "1" else "1")
    assert env(load(name, tmp_path)["arm"])["B601_GRIPPER"] == value


BOX = "0.15,-0.25,0.032,0.50,0.25,0.50"  # bring-up P9.2: floor = the measured table (+0.0017 m) + 3 cm; the walls


def test_real_command_flow_drives_the_gripper_inside_the_measured_box(tmp_path, monkeypatch):
    # README "The command flow on the real arm": b601_rs_real with dora-moveit's arm_command app and the box measured
    # at P9.2, rendered as the README's command renders it; the gripper reaches the arm only through the gate; the
    # app's ports are the defaults (the real ones), whatever the shell exports
    for k, v in {"B601_GRIPPER": "0", "B601_BUS": "fake", "B601_ENABLE": "0", "ARM_API_OPERATOR_PORT": "19988",
                 "ARM_API_APP_PORT": "19989", "ARM_COMMAND_WORKSPACE": ""}.items():
        monkeypatch.setenv(k, v)
    packages = [load_package(REPO), load_package(BUILTIN_PACKAGES["arm_command"])]
    req = FlowRequest(adapter="b601_rs_real", app="arm_command", set={"ARM_COMMAND_WORKSPACE": BOX},
                      name="b601_rs_command_real")
    nodes = {n["id"]: n for n in render_flow(packages, req, tmp_path / "ws", python=sys.executable).dataflow["nodes"]}
    arm, app = env(nodes["arm"]), env(nodes["app"])
    assert (arm["B601_BUS"], arm["B601_ENABLE"], arm["B601_GRIPPER"]) == ("motorbridge", "1", "1")
    assert nodes["arm"]["inputs"]["end_effector"] == "arm_gate/end_effector"
    assert nodes["arm_gate"]["inputs"]["end_effector_in"] == "app/end_effector_request"
    assert app["ARM_COMMAND_WORKSPACE"] == BOX
    assert (app["ARM_API_OPERATOR_PORT"], app["ARM_API_APP_PORT"]) == ("9988", "9989")


def test_gripper_pinned_on_every_node_adapter():
    for name, adapter in load_package(REPO).adapters.items():
        if name != "b601_rs_sim":
            assert "B601_GRIPPER" in adapter.pinned and "B601_GRIPPER" in adapter.env, name


# What the trajectory executor of a real flow runs with, every variable the renderer writes, at today's values. A
# change of a dora-moveit default (or of the manifest's tolerances) fails here before it reaches the arm.
REAL_EXECUTOR_ENV = {
    "ROBOT_CONFIG_MODULE": "", "ARM_CONTROLLER_MODE": "setpoint", "ARM_CONTROLLER_TIMING": "exact",
    "EXEC_VELOCITY_SCALE": "0.5", "EXEC_ACCEL_SCALE": "0.5", "ARRIVAL_TOLERANCE": "0.04",
    "ARRIVAL_TIMEOUT_S": "2.0", "SETPOINT_EXPIRY_S": "0.1", "START_LIMIT_TOLERANCE": "0.05",
}
SHELL_NOISE = {  # what a shell might have left exported; none of it may reach the real flows' executor or arm
    "ARRIVAL_TOLERANCE": "0.5", "ARRIVAL_TIMEOUT_S": "60", "SETPOINT_EXPIRY_S": "5", "START_LIMIT_TOLERANCE": "1",
    "EXEC_VELOCITY_SCALE": "1.0", "EXEC_ACCEL_SCALE": "1.0", "ARM_CONTROLLER_TIMING": "controller",
    "ARM_CONTROLLER_MODE": "trajectory", "ROBOT_CONFIG_MODULE": "some.config",
    "B601_GRAVITY": "0", "B601_HW_CONFIG": "/elsewhere/hw.yaml",
}


@pytest.mark.parametrize("name", REAL)
def test_real_executor_env_pinned(name, tmp_path, monkeypatch):
    for k, v in SHELL_NOISE.items():
        monkeypatch.setenv(k, v)
    ex = env(load(name, tmp_path)["trajectory_executor"])
    assert set(ex) == set(REAL_EXECUTOR_ENV) | {"ROBOT_DESCRIPTION", "DORA_MOVEIT_CONTRACTS"}
    assert {k: ex[k] for k in REAL_EXECUTOR_ENV} == REAL_EXECUTOR_ENV
    assert Path(ex["DORA_MOVEIT_CONTRACTS"]).is_absolute()


def test_probe_variant_keeps_the_real_arrival_tolerance(tmp_path):
    # README P8: render.py --flow b601_rs_real_full --set APP_PROBE=1 (the --set is merged with the preset's)
    nodes = load("b601_rs_real_full", tmp_path, set={"APP_PROBE": "1"})
    app = env(nodes["app"])
    assert app["APP_PROBE"] == "1"
    assert app["APP_ARRIVAL_TOLERANCE"] == "0.04" and app["APP_SCALE"] == "1.0"
    assert env(nodes["trajectory_executor"])["ARRIVAL_TOLERANCE"] == "0.04"


@pytest.mark.parametrize("name", REAL + ["b601_rs_read"])
def test_gravity_and_hw_config_written(name, tmp_path, monkeypatch):
    # the node reads both (b601_rs_node/node.py): the hardware config picks motor ids, gains, directions and fault
    # thresholds; B601_GRAVITY=0 turns off gravity compensation. Written at the node's own defaults, so a value left
    # in the shell cannot change them on the real arm
    from b601_rs_node import node as b601_node

    monkeypatch.setenv("B601_GRAVITY", "0")
    monkeypatch.setenv("B601_HW_CONFIG", "/elsewhere/hw.yaml")
    arm = env(load(name, tmp_path)["arm"])
    assert arm["B601_GRAVITY"] == "1"
    hw = Path(arm["B601_HW_CONFIG"])
    assert hw == REPO / "config" / "b601_rs.hw.yaml" == b601_node.REPO / "config" / "b601_rs.hw.yaml"
    assert hw.is_file()


def test_real_and_read_adapters_pin_gravity_and_hw_config():
    adapters = load_package(REPO).adapters
    for name in ("b601_rs_real", "b601_rs_read"):
        assert {"B601_BUS", "B601_ENABLE", "B601_GRAVITY", "B601_HW_CONFIG"} <= set(adapters[name].pinned), name
