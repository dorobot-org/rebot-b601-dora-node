"""ArmController against a fake CAN bus: the safety behaviour the hardware node relies on."""

import numpy as np
import pytest
from conftest import hw_variant

from b601_rs_node.bus import FakeBus
from b601_rs_node.controller import ArmController
from b601_rs_node.hwconfig import load_hw_config

from conftest import REPO

HW = load_hw_config(REPO / "config" / "b601_rs.hw.yaml")
LOWER = np.array([-2.5, 0.0, 0.0, -1.39, -1.57, -2.26])
UPPER = np.array([2.5, 2.96, 3.14, 1.57, 1.57, 2.26])
VMAX = np.array([1.0, 1.0, 1.0, 1.5, 1.5, 1.5])
DT = 1.0 / HW.control_hz


def make(start_joints=(0.0, 0.2, 0.3, 0.0, 0.0, 0.0), **bus_kw):
    bus = FakeBus(HW, start_joints=start_joints, **bus_kw)
    return bus, ArmController(bus, HW, LOWER, UPPER, VMAX)


def test_read_only_never_enables_or_commands():
    bus, arm = make()
    arm.start(enable=False)
    for _ in range(10):
        q, _ = arm.tick()
    assert bus.enable_calls == 0 and bus.commands == []
    assert np.allclose(q, [0.0, 0.2, 0.3, 0.0, 0.0, 0.0])


def test_enable_holds_measured_position():
    bus, arm = make()
    arm.start(enable=True)
    arm.tick()
    first = bus.last_command_joints()
    assert np.allclose(first, [0.0, 0.2, 0.3, 0.0, 0.0, 0.0])


def test_mapping_direction_and_offset_round_trip():
    hw = hw_variant(directions=[1, 1, -1, 1, 1, 1], offsets=[0, 0, 0, 0, 0.2, 0])
    bus = FakeBus(hw, start_joints=(0.1, 0.2, 0.3, 0.4, 0.5, 0.6))
    arm = ArmController(bus, hw, LOWER, UPPER, VMAX)
    arm.start(enable=False)
    q, _ = arm.tick()
    assert np.allclose(q, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert bus.motor_pos("joint3") == pytest.approx(-0.3)  # direction -1
    assert bus.motor_pos("joint5") == pytest.approx(0.3)  # offset 0.2


def test_step_limited_toward_target():
    bus, arm = make()
    arm.start(enable=True)
    arm.tick()
    assert arm.set_target([0.0, 0.2, 0.3, 0.0, 0.0, 0.0])  # first command: where the arm is
    assert arm.set_target([1.0, 0.2, 0.3, 0.0, 0.0, 0.0])
    arm.tick()
    assert bus.last_command_joints()[0] == pytest.approx(VMAX[0] * DT)


def test_command_outside_limits_rejected_and_latched():
    bus, arm = make()
    arm.start(enable=True)
    arm.tick()
    assert not arm.set_target([0.0, -0.5, 0.3, 0.0, 0.0, 0.0])
    assert arm.status()["fault"] and "joint2" in arm.status()["fault"]
    assert not arm.set_target([0.0, 0.2, 0.3, 0.0, 0.0, 0.0])  # latched until release
    arm.tick()
    assert np.allclose(bus.last_command_joints(), [0.0, 0.2, 0.3, 0.0, 0.0, 0.0])  # holds


def test_wrong_length_command_rejected():
    bus, arm = make()
    arm.start(enable=True)
    assert not arm.set_target([0.0] * 7)


def test_stale_feedback_estops():
    bus, arm = make()
    arm.start(enable=True)
    bus.freeze("joint4")
    for _ in range(HW.stale_feedback_ticks + 1):
        arm.tick()
    s = arm.status()
    assert s["estop"] and "joint4" in s["fault"]
    assert bus.last_kp("joint1") == 0.0 and bus.last_kd("joint1") > 0.0


def test_tracking_breach_estops():
    bus, arm = make(stuck=("joint2",))
    arm.start(enable=True)
    arm.tick()
    assert arm.set_target([0.0, 0.2, 0.3, 0.0, 0.0, 0.0])
    assert arm.set_target([0.0, 1.2, 0.3, 0.0, 0.0, 0.0])
    for _ in range(200):
        arm.tick()
        if arm.status()["estop"]:
            break
    assert arm.status()["estop"] and "tracking" in arm.status()["fault"]


def test_estop_latched_and_release_reseeds_at_measured():
    bus, arm = make()
    arm.start(enable=True)
    arm.tick()
    arm.estop("operator")
    assert not arm.set_target([0.0, 0.2, 0.3, 0.0, 0.0, 0.0])
    for _ in range(5):
        arm.tick()
    assert arm.status()["estop"]
    bus.move_by_hand("joint1", 0.25)
    arm.release()
    arm.tick()
    assert not arm.status()["estop"] and arm.status()["fault"] is None
    assert bus.last_command_joints()[0] == pytest.approx(0.25)
    assert bus.last_kp("joint1") > 0.0


def test_start_fails_without_feedback():
    bus, arm = make(silent=("joint6",))
    with pytest.raises(RuntimeError, match="joint6"):
        arm.start(enable=True)
    assert bus.enable_calls == 0


def test_close_only_disables():
    bus, arm = make()
    arm.start(enable=True)
    arm.tick()
    n = len(bus.commands)
    arm.close()
    assert bus.disable_calls >= 1 and len(bus.commands) == n


def test_first_target_far_from_measured_rejected():
    # dora-moveit's executor sends SAFE_CONFIG on its first tick wherever the arm is: refuse to jump there.
    bus, arm = make(start_joints=(0.5, 0.2, 0.3, 0.0, 0.0, 0.0))
    arm.start(enable=True)
    arm.tick()
    assert not arm.set_target([0.0, 0.2, 0.3, 0.0, 0.0, 0.0])
    assert "first command" in arm.status()["fault"]


def test_first_target_near_measured_accepted_then_free():
    bus, arm = make(start_joints=(0.5, 0.2, 0.3, 0.0, 0.0, 0.0))
    arm.start(enable=True)
    arm.tick()
    assert arm.set_target([0.51, 0.2, 0.3, 0.0, 0.0, 0.0])
    assert arm.set_target([1.0, 0.2, 0.3, 0.0, 0.0, 0.0])


def test_command_just_outside_limits_clipped():
    # P3 (2026-12-02): joints 2 and 3 rest on their stops a little below the URDF's lower limit 0 (-0.022), and
    # the executor's trajectories start at the measured position. Within limit_tolerance: clipped, not refused.
    assert HW.limit_tolerance == pytest.approx(0.03)
    bus, arm = make(start_joints=(0.0, -0.022, -0.001, 0.0, 0.0, 0.0))
    arm.start(enable=True)
    assert arm.set_target([0.0, -0.022, -0.001, 0.0, 0.0, 0.0])
    assert arm.fault is None
    assert arm.target[1] == 0.0 and arm.target[2] == 0.0
    assert arm.set_target([0.0, 0.05, 0.05, 0.0, 0.0, 0.0])


def test_command_beyond_tolerance_still_refused():
    bus, arm = make(start_joints=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    arm.start(enable=True)
    assert not arm.set_target([0.0, -0.031, 0.0, 0.0, 0.0, 0.0])
    assert "joint2" in arm.fault


def test_hold_adds_gravity_feedforward_clipped_per_motor():
    hw = hw_variant(directions=[1, 1, -1, 1, 1, 1])
    bus = FakeBus(hw, start_joints=(0.0, 0.2, 0.3, 0.0, 0.0, 0.0))
    arm = ArmController(bus, hw, LOWER, UPPER, VMAX, gravity=lambda q: np.array([0.0, 20.0, 6.0, 2.0, -5.0, 0.0]))
    arm.start(enable=True)
    arm.tick()
    tau = {c[0]: c[5] for c in bus.commands[-6:]}
    # joint2 clipped to its RS06 limit 10; joint3 direction -1; joint5 clipped to its RS00 limit 3
    assert tau == pytest.approx({"joint1": 0.0, "joint2": 10.0, "joint3": -6.0, "joint4": 2.0, "joint5": -3.0,
                                 "joint6": 0.0})


def test_gravity_uses_the_measured_position():
    seen = []
    bus, _ = make(start_joints=(0.0, 0.2, 0.3, 0.0, 0.0, 0.0))
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, gravity=lambda q: seen.append(np.array(q)) or np.zeros(6))
    arm.start(enable=True)
    arm.tick()
    assert np.allclose(seen[-1], [0.0, 0.2, 0.3, 0.0, 0.0, 0.0])


def test_estop_drops_feedforward():
    bus, _ = make()
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, gravity=lambda q: np.full(6, 2.0))
    arm.start(enable=True)
    arm.estop("test")
    arm.tick()
    assert all(c[3] == 0.0 and c[5] == 0.0 for c in bus.commands[-6:])


def test_no_gravity_model_no_feedforward():
    bus, arm = make()
    arm.start(enable=True)
    arm.tick()
    assert all(c[5] == 0.0 for c in bus.commands)


def test_overtemperature_estops():
    # P3 with gravity feedforward (2026-12-02): MOS temperature rose 29 -> 36 C in 90 s while holding
    assert HW.max_temperature_c == pytest.approx(70.0)
    bus, arm = make()
    arm.start(enable=True)
    bus.temps["joint3"] = 70.5
    arm.tick()
    assert arm.estopped and "joint3" in arm.fault and "70.5" in arm.fault
