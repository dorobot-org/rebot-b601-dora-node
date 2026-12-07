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


def test_fake_start_pose_from_the_environment():
    # L1 from the real arm's rest reading: joints 2 and 3 on their hard stops, below the lower limit 0
    arm, enable = build_controller({"B601_BUS": "fake", "B601_ENABLE": "1",
                                    "B601_FAKE_START": "0, -0.022, -0.022, 0, 0, 0"})
    arm.start(enable=enable)
    assert arm.read(0.0) is None
    assert arm.q.tolist() == pytest.approx([0.0, -0.022, -0.022, 0.0, 0.0, 0.0])


@pytest.mark.parametrize("value", ["0,0,0", "0,0,0,0,0,0,0", "0,x,0,0,0,0", "0,nan,0,0,0,0", "0,inf,0,0,0,0"])
def test_fake_start_pose_must_be_six_finite_numbers(value):
    with pytest.raises(ValueError, match="B601_FAKE_START"):
        build_controller({"B601_BUS": "fake", "B601_FAKE_START": value})


def test_fake_start_pose_is_ignored_on_the_real_bus(capsys):
    arm, enable = build_controller({"B601_FAKE_START": "0,-0.022,-0.022,0,0,0"})
    assert isinstance(arm.bus, MotorBridgeBus) and enable is False
    assert "B601_FAKE_START" in capsys.readouterr().err  # said so, not silently


def test_gravity_feedforward_on_by_default():
    from b601_rs_node.gravity import GravityModel

    arm, _ = build_controller({"B601_BUS": "fake"})
    assert isinstance(arm.gravity, GravityModel)
    assert build_controller({"B601_BUS": "fake", "B601_GRAVITY": "0"})[0].gravity is None


def _fake_arm(monkeypatch, enable=True, start=None):
    """build_controller on the fake bus (motors on unless ``enable`` False), on a fake clock (close() damps until
    still)."""
    from conftest import FakeClock

    import b601_rs_node.node as node_mod

    real = node_mod.build_controller

    def build(env=None, desc=None):
        arm, on = real({"B601_BUS": "fake", "B601_ENABLE": "1" if enable else ""}, desc)
        clock = FakeClock()
        arm.clock, arm.sleep = clock, clock.sleep
        for j, q in zip(arm.hw.joints, start or ()):  # where the fake arm is before the node reads it
            arm.bus.move_by_hand(j, q)
        built.append(arm)
        return arm, on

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


def run_node(monkeypatch, events, env=None, enable=True, start=None):
    """main() on the fake arm with a stub Node; returns (node, the arm)."""
    import b601_rs_node.node as node_mod

    built = _fake_arm(monkeypatch, enable, start)
    clock = FakeClock(100.0)
    node = StubNode(events + [{"type": "STOP"}], clock)
    node_mod.main(node_factory=lambda: node, env={"B601_BUS": "fake", "B601_ENABLE": "1", **(env or {})},
                  clock=clock, wall=clock)
    return node, built[0]


def outputs(node, port, decode):
    return [(t, decode(v)) for t, p, v in node.sent if p == port]


def test_status_reports_contract_1_2(monkeypatch):
    node, _ = run_node(monkeypatch, [tick(), tick()])
    statuses = outputs(node, "arm_status", decode_status)
    assert statuses and all(s.contract == "1.2" for _, s in statuses)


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
    assert all(s.contract == "1.2" and s.mode == "setpoint" and s.enabled for _, s in statuses)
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


def test_controller_and_core_limits_come_from_the_description(monkeypatch, tmp_path):
    # main() loads ROBOT_DESCRIPTION once; the hardware layer and the contract core both take its limits
    import yaml

    import b601_rs_node.node as node_mod
    from dora_moveit.description.arm import load_arm_description

    data = yaml.safe_load((REPO / "arms" / "b601_rs.arm.yaml").read_text())
    for i, j in enumerate(data["chains"]["main"]["joints"]):  # limits that are not the committed ones
        j["lower"], j["upper"], j["velocity"] = -1.0 - 0.1 * i, 1.0 + 0.1 * i, 0.5 + 0.1 * i
        j["acceleration"] = 2.0 + i
    path = tmp_path / "other.arm.yaml"
    path.write_text(yaml.safe_dump(data))
    desc = load_arm_description(path)
    joints = desc.chains[0].joints

    cores = []
    real_make_core = node_mod.make_core
    monkeypatch.setattr(node_mod, "make_core", lambda d: cores.append(real_make_core(d)) or cores[-1])
    node, arm = run_node(monkeypatch, [tick()], env={"ROBOT_DESCRIPTION": str(path)})

    assert arm.lower.tolist() == [j.lower for j in joints] and arm.upper.tolist() == [j.upper for j in joints]
    assert arm.vmax.tolist() == [j.velocity for j in joints]
    assert arm.amax.tolist() == [j.acceleration for j in joints]
    (core,) = cores
    assert core.lower[CHAIN].tolist() == [j.lower for j in joints]
    assert core.upper[CHAIN].tolist() == [j.upper for j in joints]


# ---------------------------------------------------------------- exit

def test_exit_says_the_motors_were_disabled(monkeypatch, capsys):
    run_node(monkeypatch, [tick()])
    out = capsys.readouterr().out
    assert "[b601_rs] motors disabled" in out


def test_exit_read_only_says_so(monkeypatch, capsys):
    node, arm = run_node(monkeypatch, [tick()], enable=False)
    out = capsys.readouterr().out
    assert arm.bus.enable_calls == 0
    assert "motors disabled" not in out and "read only: the motors were never enabled" in out


def test_exit_when_the_disable_did_not_reach_the_motors(monkeypatch, capsys):
    from b601_rs_node.bus import FakeBus

    monkeypatch.setattr(FakeBus, "close", lambda self, disable=True: False)  # e.g. CAN down: disable_all failed
    run_node(monkeypatch, [tick()])
    captured = capsys.readouterr()
    assert "motors disabled" not in captured.out
    assert "disable did not reach the motors" in captured.err


def test_truth_log_closed_even_if_closing_the_arm_raises(monkeypatch, capsys):
    import b601_rs_node.node as node_mod
    from b601_rs_node.controller import ArmController

    closed = []
    monkeypatch.setattr(node_mod.ContractPorts, "close", lambda self: closed.append(True))

    def broken_close(self, lower=False):
        raise RuntimeError("bus driver crashed")

    monkeypatch.setattr(ArmController, "close", broken_close)
    with pytest.raises(RuntimeError, match="bus driver crashed"):
        run_node(monkeypatch, [tick()])
    captured = capsys.readouterr()
    assert closed == [True]
    assert "motors disabled" not in captured.out
    assert "may still be enabled" in captured.err


def test_exit_left_damping_says_so(monkeypatch, capsys):
    from b601_rs_node.controller import ArmController

    monkeypatch.setattr(ArmController, "exit_damp", lambda self, *a, **k: False)  # never still within 8 s
    node, arm = run_node(monkeypatch, [tick()])
    captured = capsys.readouterr()
    assert "motors disabled" not in captured.out
    assert "motors left damping (kp 0), not disabled" in captured.err
    assert arm.bus.enabled is True  # left on, damping


def test_exit_damping_failed_says_so_and_never_disables(monkeypatch, capsys):
    from b601_rs_node.controller import ArmController

    def failed(self, *a, **k):
        self.exit_error = OSError(105, "No buffer space available")
        return False

    monkeypatch.setattr(ArmController, "exit_damp", failed)
    node, arm = run_node(monkeypatch, [tick()])
    captured = capsys.readouterr()
    assert "motors disabled" not in captured.out
    assert ("WARNING: damping on exit failed (bus error): motors not disabled, left on the last frame that reached "
            "them — support the arm and cut the 48 V once it rests") in captured.err
    assert arm.bus.enabled is True and arm.bus.disable_calls == 0


@pytest.mark.parametrize("outcome", ["damping", "disabled"])
def test_exit_lines_on_a_broken_stdout_and_stderr_do_not_raise(monkeypatch, outcome):
    # `dora run` died: the node's pipes are gone; the exit lines are dropped, close() decided the motors already
    import sys

    from b601_rs_node.controller import ArmController

    class Broken:
        def write(self, *a):
            raise BrokenPipeError(32, "Broken pipe")

        def flush(self):
            raise BrokenPipeError(32, "Broken pipe")

    monkeypatch.setattr(ArmController, "exit_damp", lambda self, *a, **k: outcome == "disabled")
    import b601_rs_node.node as node_mod

    real_close = node_mod.ContractPorts.close

    def close_then_break(self):
        real_close(self)
        monkeypatch.setattr(sys, "stdout", Broken())
        monkeypatch.setattr(sys, "stderr", Broken())

    monkeypatch.setattr(node_mod.ContractPorts, "close", close_then_break)
    node, arm = run_node(monkeypatch, [tick()])
    assert arm.bus.enabled is (outcome == "damping")


LIFTED = [0.0, 0.6, 0.64, 0.0, 0.0, 0.0]


def test_exit_lowers_a_lifted_arm_when_nothing_is_latched(monkeypatch, capsys):
    node, arm = run_node(monkeypatch, [tick() for _ in range(5)], start=LIFTED)
    out = capsys.readouterr().out
    assert "[b601_rs] lowering the arm onto its stops" in out and "[b601_rs] motors disabled" in out
    assert arm.bus.disable_calls >= 1 and arm.at_rest()


def test_exit_after_an_estop_does_not_lower_and_never_disables_a_lifted_arm(monkeypatch, capsys):
    events = [tick() for _ in range(3)] + [request("estop", encode_estop("op"))] + [tick() for _ in range(5)]
    node, arm = run_node(monkeypatch, events, start=LIFTED)
    captured = capsys.readouterr()
    assert "lowering the arm" not in captured.out
    assert "arm not at rest on its stops: motors left damping" in captured.err
    assert arm.bus.enabled is True and not arm.at_rest()


def test_an_error_in_the_event_loop_does_not_lower(monkeypatch, capsys):
    import b601_rs_node.node as node_mod

    real = node_mod.ContractPorts.handle
    calls = []

    def handle(self, event):
        calls.append(event)
        if len(calls) == 4:
            raise RuntimeError("bug")
        return real(self, event)

    monkeypatch.setattr(node_mod.ContractPorts, "handle", handle)
    with pytest.raises(RuntimeError, match="bug"):
        run_node(monkeypatch, [tick() for _ in range(6)], start=LIFTED)
    captured = capsys.readouterr()
    assert "lowering the arm" not in captured.out
    assert "arm not at rest on its stops" in captured.err


# ---------------------------------------------------------------- contract 1.2 stamps on ContractPorts

def _ports(enabled=False, frozen=()):
    """ContractPorts on the fake arm; the arm's frame times and the stamper's clock come from one fake clock."""
    from b601_rs_node.adapter import B601Adapter, make_core
    from b601_rs_node.node import ContractPorts, load_description
    from dora_moveit.controller.truth import TruthLog

    clock = FakeClock(100.0)
    desc = load_description({})
    arm, _ = build_controller({"B601_BUS": "fake"}, desc)
    arm.mono_ns = lambda: int(round(clock() * 1e9))
    adapter = B601Adapter(arm, make_core(desc), desc.chains[0].name, enabled, wall=clock)
    sent = []
    ports = ContractPorts(adapter, lambda port, value, metadata=None: sent.append((port, value)), TruthLog(None),
                          clock, clock)
    for j in frozen:
        arm.bus.freeze(j)  # gives no fresh frame
    arm.start(enable=enabled)
    return ports, clock, sent


def _sent(sent, port, decode):
    return [decode(v) for p, v in sent if p == port]


def test_states_and_statuses_are_stamped_with_their_own_seq():
    ports, clock, sent = _ports()
    for _ in range(4):
        clock.sleep(TICK_S)
        ports.handle(tick())
    states = _sent(sent, "arm_joint_state", decode_state)
    statuses = _sent(sent, "arm_status", decode_status)
    assert [s.source.seq for s in states] == [1, 2, 3, 4]
    assert [s.source.seq for s in statuses] == list(range(1, len(statuses) + 1))
    assert states[0].source.stamp_mono_ns == int(round(100.02 * 1e9))
    assert len({s.source.source_instance for s in states + statuses}) == 1


def test_unsent_status_takes_no_seq():
    ports, clock, sent = _ports()
    clock.sleep(TICK_S)
    ports.handle(tick())
    n = len(_sent(sent, "arm_status", decode_status))
    ports.send_status(clock())  # unchanged, period not elapsed: built, not sent
    ports.send_status(clock())
    assert len(_sent(sent, "arm_status", decode_status)) == n
    clock.sleep(0.2)
    ports.send_status(clock())
    seqs = [s.source.seq for s in _sent(sent, "arm_status", decode_status)]
    assert seqs == list(range(1, n + 2))


def test_status_between_cycles_keeps_read_stamp():
    ports, clock, sent = _ports()
    clock.sleep(TICK_S)
    ports.handle(tick())
    read = _sent(sent, "arm_joint_state", decode_state)[-1].source.stamp_mono_ns
    clock.sleep(0.005)  # a stop arrives between control cycles
    ports.handle(request("stop", encode_request("s1")))
    last = _sent(sent, "arm_status", decode_status)[-1]
    assert last.stop is not None and last.stop.id == "s1"
    assert last.source.stamp_mono_ns == read  # never ahead of the measurement
    assert last.stop.stamp_mono_ns == int(round(clock() * 1e9)) > read
    seqs = [s.source.seq for s in _sent(sent, "arm_status", decode_status)]
    assert seqs == list(range(1, len(seqs) + 1))


def test_status_before_the_first_read_is_stamped_with_the_start():
    ports, clock, sent = _ports()
    assert ports.adapter.read_ns is None  # no control cycle yet
    start = ports.start_ns
    clock.sleep(0.01)
    ports.handle(request("stop", encode_request("s0")))
    first = _sent(sent, "arm_status", decode_status)[0]
    assert first.source.stamp_mono_ns == start


def test_no_joint_state_until_every_motor_has_answered():
    ports, clock, sent = _ports(frozen=("joint3",))
    start = ports.start_ns
    for _ in range(3):
        clock.sleep(TICK_S)
        ports.handle(tick())
    assert _sent(sent, "arm_joint_state", decode_state) == []  # held, no joint seq consumed
    statuses = _sent(sent, "arm_status", decode_status)
    assert statuses and all(s.source.stamp_mono_ns >= start for s in statuses)
    ports.adapter.arm.bus.frozen.clear()  # the motor answers
    clock.sleep(TICK_S)
    ports.handle(tick())
    states = _sent(sent, "arm_joint_state", decode_state)
    assert [s.source.seq for s in states] == [1]
    assert states[0].source.stamp_mono_ns >= start
    seqs = [s.source.seq for s in _sent(sent, "arm_status", decode_status)]
    assert seqs == list(range(1, len(seqs) + 1))


def test_stamps_carry_the_read_uncertainty():
    # motors on (fake bus): the frames of a cycle answer the previous cycle's MIT commands; the stamp is when those
    # went out and the uncertainty runs to this cycle's poll
    ports, clock, sent = _ports(enabled=True)
    for _ in range(4):
        clock.sleep(TICK_S)
        ports.handle(tick())
    states = _sent(sent, "arm_joint_state", decode_state)
    assert len(states) == 4
    for k, s in enumerate(states[1:], start=2):  # tick k at 100 + k * TICK_S answers tick k - 1's commands
        assert s.source.stamp_mono_ns == int(round((100.0 + (k - 1) * TICK_S) * 1e9))
        assert s.source.uncertainty_ns == int(round(TICK_S * 1e9))
    clock.sleep(0.005)
    ports.handle(request("stop", encode_request("s1")))  # a status now: the newest read, with its uncertainty
    last = _sent(sent, "arm_status", decode_status)[-1]
    assert last.stop is not None
    assert last.source.stamp_mono_ns == states[-1].source.stamp_mono_ns
    assert last.source.uncertainty_ns == states[-1].source.uncertainty_ns == int(round(TICK_S * 1e9))
