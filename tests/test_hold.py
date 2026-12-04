"""tools/hold.py (bring-up step P2) on the fake bus: holds where the arm is, then damps, then disables."""

import numpy as np
import pytest
from conftest import FakeClock

from b601_rs_node.bus import FakeBus
from test_motorbridge_bus import HW
from tools.hold import run

LIM = ([-3.0, 0.0, 0.0, -3.0, -3.0, -3.0], [3.0] * 6, [1.0] * 6)  # joints 2 and 3 rest at their lower limit 0


def ArmController(bus, hw, *lim):  # noqa: N802 - the controller on a fake clock (close() damps until still)
    from b601_rs_node.controller import ArmController as Arm

    clock = FakeClock()
    return Arm(bus, hw, *lim, clock=clock, sleep=clock.sleep)


def test_holds_then_damps_then_disables():
    bus = FakeBus(HW, start_joints=[0.1, 0.02, 0.03, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    lines = []
    report = run(arm, hold_s=0.2, damp_s=0.1, out=lines.append, sleep=lambda s: None)
    kps = {c[3] for c in bus.commands}
    assert kps & {m.kp for m in HW.motors} and 0.0 in kps  # hold frames, then damp frames
    assert bus.commands[-1][3] == 0.0  # the last frame was a damp frame
    assert bus.enabled is False
    assert report["hold_max_error"] == pytest.approx(0.0)
    assert np.allclose(report["start"], [0.1, 0.02, 0.03, 0.0, 0.0, 0.0])
    assert set(report) == {"start", "hold_max_error", "sink", "fault"}  # no always-True "damped"
    assert report["fault"] is None


def test_holds_with_the_gravity_feedforward_from_the_start():
    # the node waits for the first motion before its feedforward; hold.py holds a lifted arm, so it ramps it in
    from b601_rs_node.controller import FF_RAMP_S, ArmController as Arm

    bus = FakeBus(HW, start_joints=[0.1, 0.02, 0.03, 0.0, 0.0, 0.0])
    clock = FakeClock()
    arm = Arm(bus, HW, *LIM, gravity=lambda q: np.full(6, 1.0), clock=clock, sleep=clock.sleep)
    run(arm, hold_s=FF_RAMP_S + 0.2, damp_s=0.1, out=lambda s: None, sleep=clock.sleep)
    assert any(c[5] == pytest.approx(1.0) for c in bus.commands)


def test_fault_while_holding_stops_the_hold():
    bus = FakeBus(HW, start_joints=[0.1, 0.02, 0.03, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    lines = []

    def sleep(s):
        bus.temps["joint2"] = 75.0

    report = run(arm, hold_s=1.0, damp_s=0.1, out=lines.append, sleep=sleep)
    assert report["fault"] == "over_temperature:joint2"
    assert any("over_temperature:joint2" in line for line in lines)
    assert bus.commands[-1][3] == 0.0 and bus.enabled is False


def test_no_feedback_refuses_to_enable():
    bus = FakeBus(HW, start_joints=[0.0] * 6, silent={"joint2"})
    arm = ArmController(bus, HW, *LIM)
    with pytest.raises(RuntimeError, match="joint2"):
        run(arm, hold_s=0.1, damp_s=0.1, out=lambda s: None, sleep=lambda s: None)
    assert bus.enable_calls == 0


def test_min_lift_refuses_to_enable_at_rest():
    # P2b-2 (2026-12-02): the arm was still at rest when the hold started; the lifted-pose test needs it lifted
    bus = FakeBus(HW, start_joints=[0.0, -0.02, 0.0, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    lines = []
    with pytest.raises(RuntimeError, match="joint2"):
        run(arm, hold_s=0.1, damp_s=0.1, out=lines.append, sleep=lambda s: None, min_lift=0.3)
    assert bus.enable_calls == 0
    assert "motors disabled" not in lines and any("never enabled" in line for line in lines)


def test_min_lift_met_enables():
    bus = FakeBus(HW, start_joints=[0.0, 0.5, 0.8, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    report = run(arm, hold_s=0.1, damp_s=0.1, out=lambda s: None, sleep=lambda s: None, min_lift=0.3)
    assert report["fault"] is None and bus.enable_calls == 1


def test_waits_for_a_steady_lift_before_enabling():
    bus = FakeBus(HW, start_joints=[0.0, -0.02, 0.0, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    calls = []

    def sleep(s):  # the person lifts the arm on the 5th read and then holds it still
        calls.append(s)
        if len(calls) == 5:
            bus.move_by_hand("joint2", 0.5)
            bus.move_by_hand("joint3", 0.8)
        assert bus.enable_calls == 0 or len(calls) > 5 + 10  # never enabled before 2 s (10 reads) steady

    report = run(arm, hold_s=0.1, damp_s=0.1, out=lambda s: None, sleep=sleep, min_lift=0.3, wait_lift=30.0)
    assert bus.enable_calls == 1
    assert report["start"][1] == pytest.approx(0.5)


def test_wait_lift_times_out_without_enabling():
    bus = FakeBus(HW, start_joints=[0.0, -0.02, 0.0, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    with pytest.raises(RuntimeError, match="not lifted"):
        run(arm, hold_s=0.1, damp_s=0.1, out=lambda s: None, sleep=lambda s: None, min_lift=0.3, wait_lift=2.0)
    assert bus.enable_calls == 0


def test_says_when_the_disable_did_not_reach_the_motors():
    class NoDisableBus(FakeBus):
        def close(self, disable=True):
            super().close(disable)
            return False  # MotorBridgeBus: disable_all failed (e.g. CAN interface down)

    bus = NoDisableBus(HW, start_joints=[0.1, 0.02, 0.03, 0.0, 0.0, 0.0])
    lines = []
    run(ArmController(bus, HW, *LIM), hold_s=0.1, damp_s=0.1, out=lines.append, sleep=lambda s: None)
    assert "motors disabled" not in lines and any("did not reach the motors" in line for line in lines)
