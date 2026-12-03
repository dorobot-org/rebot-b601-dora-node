"""build_controller: which bus, whether the motors are powered, and the joint-name check."""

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


def test_legacy_ports_drive_the_adapter():
    # until Task 3 rewires the node to the contract ports: joint_commands become setpoints of the adapter
    from b601_rs_node.node import LegacyPorts

    arm, enable = build_controller({"B601_BUS": "fake", "B601_ENABLE": "1"})
    arm.start(enable=enable)
    ports = LegacyPorts(arm, enable)
    target = [0.3, 0.2, 0.1, 0.0, 0.0, 0.0]
    out = None
    for i in range(150):
        ports.joint_commands([0.0] * 6 if i == 0 else target, i * 0.02)
        out = ports.tick(i * 0.02) or out
    q, qd, status = out
    assert q.tolist() == pytest.approx(target, abs=1e-6)
    assert status["enabled"] is True and status["estop"] is False and status["fault"] is None
    ports.estop(3.0)
    q, qd, status = ports.tick(3.02)
    assert status["estop"] is True
    ports.release(3.03)
    q, qd, status = ports.tick(3.04)
    assert status["estop"] is False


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

    def build(env=None):
        arm, enable = real({"B601_BUS": "fake", "B601_ENABLE": "1"})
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

    with pytest.raises(RuntimeError):
        node_mod.main(node_factory=BrokenNode)
    bus = built[0].bus
    assert bus.enabled is False and built[0].enabled is False
    if fail_at == "node":
        assert bus.enable_calls == 0  # the node is made before the motors are switched on
    else:
        assert bus.enable_calls == 1 and bus.disable_calls >= 1
