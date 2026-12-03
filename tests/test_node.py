"""The dora node: build_controller (which bus, whether the motors are powered, the joint-name check) and the
contract ports (tick, joint_setpoint, stop, estop, release -> arm_joint_state, arm_status) on a stub dora Node."""

from pathlib import Path

import pytest

from b601_rs_node.bus import FakeBus, MotorBridgeBus
from b601_rs_node.node import build_controller

REPO = Path(__file__).resolve().parents[1]


def test_default_is_motorbridge_and_read_only():
    arm, enable = build_controller({})
    assert isinstance(arm.bus, MotorBridgeBus)
    assert enable is False


def test_fake_bus_enabled_only_by_exactly_1():
    arm, enable = build_controller({"B601_BUS": "fake", "B601_ENABLE": "1"})
    assert isinstance(arm.bus, FakeBus) and enable is True
    for value in ("true", "yes", "0", ""):
        assert build_controller({"B601_BUS": "fake", "B601_ENABLE": value})[1] is False


def test_joint_names_must_match(tmp_path):
    hw = (REPO / "config" / "b601_rs.hw.yaml").read_text().replace("joint6", "wrist_roll")
    (tmp_path / "hw.yaml").write_text(hw)
    with pytest.raises(RuntimeError, match="wrist_roll"):
        build_controller({"B601_HW_CONFIG": str(tmp_path / "hw.yaml")})


def test_fake_arm_runs_from_home():
    arm, enable = build_controller({"B601_BUS": "fake", "B601_ENABLE": "1"})
    arm.start(enable=enable)
    assert arm.read(0.0) is None
    assert arm.q.tolist() == pytest.approx([0.0] * 6)


def test_gravity_feedforward_on_by_default():
    from b601_rs_node.gravity import GravityModel

    arm, _ = build_controller({"B601_BUS": "fake"})
    assert isinstance(arm.gravity, GravityModel)
    assert build_controller({"B601_BUS": "fake", "B601_GRAVITY": "0"})[0].gravity is None


def _fake_arm(monkeypatch):
    """build_controller on the fake bus with motors on, on a fake clock (close() damps until still)."""
    from conftest import FakeClock

    import b601_rs_node.node as node_mod

    real = node_mod.build_controller

    def build(env=None, desc=None):
        arm, enable = real({"B601_BUS": "fake", "B601_ENABLE": "1"}, desc)
        clock = FakeClock()
        arm.clock, arm.sleep = clock, clock.sleep
        built.append(arm)
        return arm, enable

    built = []
    monkeypatch.setattr(node_mod, "build_controller", build)
    return built


@pytest.mark.parametrize("fail_at", ["node", "loop"])
def test_failure_before_the_loop_still_disables(monkeypatch, fail_at):
    # a failure after the build (creating the dora node, or the event loop itself) must never leave the motors on
    import b601_rs_node.node as node_mod

    built = _fake_arm(monkeypatch)

    class BrokenNode:
        def __init__(self):
            if fail_at == "node":
                raise RuntimeError("no dora daemon")

        def __iter__(self):
            raise RuntimeError("event stream broken")

        def send_output(self, *args):
            pass

    with pytest.raises(RuntimeError):
        node_mod.main(node_factory=BrokenNode)
    bus = built[0].bus
    assert bus.enabled is False and built[0].enabled is False
    if fail_at == "node":
        assert bus.enable_calls == 0  # the node is made before the motors are switched on
    else:
        assert bus.enable_calls == 1 and bus.disable_calls >= 1


# ---------------------------------------------------------------- contract ports on a stub dora Node

import json  # noqa: E402

from conftest import FakeClock  # noqa: E402

import pyarrow as pa  # noqa: E402

from dora_moveit.controller.messages import (  # noqa: E402
    ChainTarget,
    Setpoint,
    decode_state,
    decode_status,
    encode,
    encode_estop,
    encode_request,
)

CHAIN = "main"
NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")
TICK_S = 0.02


def _raw(text: str):
    return pa.array(list(text.encode()), type=pa.uint8())


def tick():
    return {"type": "INPUT", "id": "tick", "value": pa.array([], type=pa.uint8())}


def setpoint(q, seq):
    return {"type": "INPUT", "id": "joint_setpoint",
            "value": encode(Setpoint(seq, 0.1, {CHAIN: ChainTarget(NAMES, tuple(float(x) for x in q))}))}


def request(port, value):
    return {"type": "INPUT", "id": port, "value": value}


class StubNode:
    """A dora Node that yields `events` (each tick 20 ms later on `clock`) and records what is sent."""

    def __init__(self, events, clock):
        self.events, self.clock, self.sent = list(events), clock, []

    def __iter__(self):
        for ev in self.events:
            if ev["type"] == "INPUT" and ev["id"] == "tick":
                self.clock.sleep(TICK_S)
            yield ev

    def send_output(self, port, value, metadata=None):
        self.sent.append((self.clock(), port, value))


def run_node(monkeypatch, events, env=None):
    """main() on the fake arm with a stub Node; returns (node, the arm)."""
    import b601_rs_node.node as node_mod

    built = _fake_arm(monkeypatch)
    clock = FakeClock(100.0)
    node = StubNode(events + [{"type": "STOP"}], clock)
    node_mod.main(node_factory=lambda: node, env={"B601_BUS": "fake", "B601_ENABLE": "1", **(env or {})},
                  clock=clock, wall=clock)
    return node, built[0]


def outputs(node, port, decode):
    return [(t, decode(v)) for t, p, v in node.sent if p == port]


def test_node_speaks_the_contract(monkeypatch, tmp_path):
    target = [0.3, 0.2, 0.1, 0.0, 0.0, 0.0]
    events = [tick() for _ in range(5)]
    for i in range(150):  # the executor's stream: one setpoint per tick, from the arm's position to the target
        q = [x * min(1.0, i / 50) for x in target]
        events += [setpoint(q, seq=i + 1), tick()]
    events += [request("estop", encode_estop("op"))] + [tick() for _ in range(20)]
    events += [request("release", encode_request("r1"))] + [tick() for _ in range(5)]
    truth = tmp_path / "truth.jsonl"
    node, arm = run_node(monkeypatch, events, env={"ARM_TRUTH_LOG": str(truth)})

    assert {p for _, p, _ in node.sent} == {"arm_joint_state", "arm_status"}
    states = outputs(node, "arm_joint_state", decode_state)
    statuses = outputs(node, "arm_status", decode_status)
    assert len(states) == len([e for e in events if e["id"] == "tick"])  # one state per 20 ms tick
    last = states[-1][1].chains[CHAIN]
    assert last.names == NAMES and last.velocity is None
    assert list(last.position) == pytest.approx(target, abs=1e-6)
    assert all(s.contract == "1.0" and s.mode == "setpoint" and s.enabled for _, s in statuses)
    assert any(s.estop is not None and s.estop.reason == "op" for _, s in statuses)
    final = statuses[-1][1]
    assert final.estop is None and final.release.id == "r1" and final.release.state == "done"
    assert final.fault is None
    # the truth log has the measured positions of every cycle, by chain, in description order
    rows = [json.loads(line) for line in truth.read_text().splitlines()]
    assert len(rows) == len(states)
    assert rows[-1]["chains"][CHAIN] == pytest.approx(target, abs=1e-6)
    assert arm.enabled is False and arm.bus.enabled is False  # closed after STOP


def test_status_on_change_at_once_else_every_100_ms(monkeypatch):
    events = [tick() for _ in range(50)] + [request("stop", encode_request("s1"))] + [tick() for _ in range(50)]
    node, _ = run_node(monkeypatch, events)
    statuses = outputs(node, "arm_status", decode_status)
    times = [t for t, _ in statuses]
    gaps = [b - a for a, b in zip(times, times[1:])]
    assert max(gaps) <= 0.2  # the contract's longest gap
    assert gaps[-5:] == pytest.approx([0.1] * 5)  # unchanged status: every 100 ms (5 ticks)
    assert len(statuses) < 0.5 * 100  # not every tick: nothing changes most of the time
    stop_at = 100.0 + 50 * TICK_S
    first_stop = next(t for t, s in statuses if s.stop is not None)
    assert first_stop == pytest.approx(stop_at)  # sent with the stop event itself, not at the next period
    assert any(s.stop.state == "confirmed" for _, s in statuses if s.stop is not None)


def test_malformed_inputs_never_crash_the_node(monkeypatch):
    events = [tick() for _ in range(5)]
    events += [request("joint_setpoint", _raw("garbage")), tick()]
    events += [request("joint_setpoint", _raw(
        '{"seq":1,"expires_in":0.1,"chains":{"main":{"names":["joint1","joint2","joint3","joint4","joint5",'
        '"joint6"],"position":[0,0,NaN,0,0,0]}}}')), tick()]
    events += [request("stop", _raw("{]")), tick()]
    events += [request("release", _raw("not json")), tick()]
    events += [request("estop", _raw("{]")), tick()]
    events += [request("release", _raw('{"id": 5}')), tick(), tick()]
    node, arm = run_node(monkeypatch, events)
    statuses = [s for _, s in outputs(node, "arm_status", decode_status)]
    faults = [s.fault for s in statuses]
    assert "setpoint_refused:format" in faults and "setpoint_refused:not_finite" in faults
    assert any(s.stop is not None and s.stop.id == "malformed_stop" for s in statuses)
    assert statuses[-1].estop is not None and statuses[-1].estop.reason == "malformed_estop"  # bad release ignored
    assert arm.bus.enabled is False  # the loop ran to STOP and closed


@pytest.mark.parametrize("port", ["joint_setpoint", "estop"])
def test_upstream_lost_stops(monkeypatch, port):
    events = [tick() for _ in range(5)] + [{"type": "INPUT_CLOSED", "id": port}] + [tick() for _ in range(20)]
    node, _ = run_node(monkeypatch, events)
    statuses = [s for _, s in outputs(node, "arm_status", decode_status)]
    assert statuses[-1].stop.id == f"upstream_lost:{port}" and statuses[-1].stop.state == "confirmed"


def test_node_failed_upstream_stops(monkeypatch):
    events = [tick()] + [{"type": "NODE_FAILED", "affected_input_ids": ["joint_setpoint"]}] + [tick()]
    node, _ = run_node(monkeypatch, events)
    statuses = [s for _, s in outputs(node, "arm_status", decode_status)]
    assert statuses[-1].stop.id == "upstream_lost:joint_setpoint"


def test_description_loaded_once(monkeypatch):
    import dora_moveit.description.arm as arm_mod

    calls = []
    real = arm_mod.load_arm_description

    def counting(path):
        calls.append(path)
        return real(path)

    monkeypatch.setattr(arm_mod, "load_arm_description", counting)
    run_node(monkeypatch, [tick()])
    assert len(calls) == 1


def test_controller_and_core_limits_come_from_the_description(tmp_path):
    from dora_moveit.description.arm import load_arm_description

    desc = load_arm_description(REPO / "arms" / "b601_rs.arm.yaml")
    arm, _ = build_controller({"B601_BUS": "fake"}, desc)
    joints = desc.chains[0].joints
    assert arm.lower.tolist() == [j.lower for j in joints] and arm.upper.tolist() == [j.upper for j in joints]
    assert arm.vmax.tolist() == [j.velocity for j in joints]
