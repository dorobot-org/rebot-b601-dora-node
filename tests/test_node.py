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
    q, _ = arm.tick()
    assert q.tolist() == pytest.approx([0.0] * 6)


def test_gravity_feedforward_on_by_default():
    from b601_rs_node.gravity import GravityModel

    arm, _ = build_controller({"B601_BUS": "fake"})
    assert isinstance(arm.gravity, GravityModel)
    assert build_controller({"B601_BUS": "fake", "B601_GRAVITY": "0"})[0].gravity is None
