"""FakeBus motor 7: an ideal motor, plus an object that stops a closing gripper."""

from pathlib import Path

import pytest

from b601_rs_node.bus import GRIPPER, FakeBus
from b601_rs_node.hwconfig import load_hw_config

HW = load_hw_config(Path(__file__).resolve().parents[1] / "config" / "b601_rs.hw.yaml")
START = [0.0] * 6


def make(start=1.0, obj=None):
    bus = FakeBus(HW, START, gripper_start=start, gripper_object=obj)
    bus.enable_all()
    return bus


def test_fake_gripper_reaches_its_target_with_kp():
    g = HW.gripper
    bus = make()
    assert bus.has_gripper and GRIPPER == "gripper"
    assert bus.gripper_motor_pos() == pytest.approx(g.to_motor(1.0))
    bus.send_mit(GRIPPER, g.to_motor(0.3), 0.0, 5.0, 0.5, 0.0)
    bus.poll()
    assert bus.gripper_motor_pos() == pytest.approx(g.to_motor(0.3))
    assert bus.state(GRIPPER)[0] == pytest.approx(g.to_motor(0.3))
    assert bus.last_gripper_frame() == (g.to_motor(0.3), 0.0, 5.0, 0.5, 0.0)
    bus.send_mit(GRIPPER, g.to_motor(0.9), 0.0, 0.0, 0.5, 0.0)  # kp 0: stays
    bus.poll()
    assert bus.gripper_motor_pos() == pytest.approx(g.to_motor(0.3))


def test_fake_gripper_stops_at_the_object():
    g = HW.gripper
    bus = make(start=1.0, obj=0.4)
    bus.send_mit(GRIPPER, g.to_motor(0.0), 0.0, 5.0, 0.5, 0.0)
    bus.poll()
    assert bus.gripper_motor_pos() == pytest.approx(g.to_motor(0.4))
    low = make(start=0.2, obj=0.4)  # opening from below the object is not stopped
    low.send_mit(GRIPPER, g.to_motor(1.0), 0.0, 5.0, 0.5, 0.0)
    low.poll()
    assert low.gripper_motor_pos() == pytest.approx(g.to_motor(1.0))


def test_fake_gripper_by_hand_and_joints_unaffected():
    bus = make()
    bus.move_gripper_by_hand(0.5)
    assert bus.gripper_motor_pos() == pytest.approx(HW.gripper.to_motor(0.5))
    assert bus.state("joint1") is not None


def test_no_gripper_motor_by_default():
    bus = FakeBus(HW, START)
    assert bus.has_gripper is False
    with pytest.raises(KeyError):
        bus.state("gripper")
