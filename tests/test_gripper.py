"""GripperMotor: motor 7 as a gripper (opening, ramp, lead bound, faults) on the fake bus."""

import pytest

from b601_rs_node.bus import GRIPPER, FakeBus
from b601_rs_node.gripper import GRIPPER_START_TOL, GripperMotor
from test_motorbridge_bus import HW

START = [0.0] * 6
G = HW.gripper
PERIOD = 1.0 / HW.control_hz


def make(start=1.0, obj=None, **kw):
    bus = FakeBus(HW, START, gripper_start=start, gripper_object=obj)
    bus.enable_all()
    grip = GripperMotor(bus, G, HW.max_temperature_c, HW.stale_feedback_ticks, HW.tracking_breach_ticks,
                        period=PERIOD, **kw)
    grip.measure()
    return bus, grip


def cycle(bus, grip, now):
    """One control tick: the shared poll, measure, read, then one frame."""
    bus.poll()
    ok = grip.measure()
    fault = grip.read(now)
    grip.send(now)
    return ok, fault


def test_measure_converts_motor_rad_to_opening():
    bus, grip = make(start=0.25)
    assert grip.measure() is True
    assert grip.opening == pytest.approx(0.25)
    assert grip.raw_opening == pytest.approx(0.25)
    bus.pos[GRIPPER] = G.to_motor(1.2)  # past open: reported clipped, raw kept for the fault checks
    grip.measure()
    assert grip.opening == 1.0 and grip.raw_opening == pytest.approx(1.2)
    assert grip.mode == "none" and grip.cmd is None


def test_send_before_any_setting_sends_nothing():
    bus, grip = make()
    grip.send(0.0)
    assert bus.commands == []


def test_move_ramps_at_max_speed():
    bus, grip = make(start=1.0)
    grip.move(0.0)
    t = 0.0
    for _ in range(25):  # 0.5 s of sends
        t += PERIOD
        cycle(bus, grip, t)
    assert grip.cmd == pytest.approx(1.0 - G.max_speed * 25 * PERIOD, abs=G.max_speed * PERIOD + 1e-9)


def test_ramp_time_step_is_clamped():
    bus, grip = make(start=1.0)
    grip.move(0.0)
    grip.send(0.0)
    grip.send(10.0)  # a stall: no jump of more than 2.5 periods
    assert grip.cmd == pytest.approx(1.0 - G.max_speed * PERIOD * 3.5)  # one period, then at most 2.5


def test_move_never_leads_by_more_than_max_lead():
    bus, grip = make(start=1.0, obj=0.6)
    grip.move(0.0)
    t = 0.0
    for _ in range(200):
        t += PERIOD
        cycle(bus, grip, t)
    assert grip.opening == pytest.approx(0.6)
    assert grip.cmd >= 0.6 - G.max_lead - 1e-9
    assert grip.cmd == pytest.approx(0.6 - G.max_lead)


def test_kp_follows_effort():
    bus, grip = make(start=0.5)
    assert G.kp_min < G.kp_max
    for effort, kp in ((0.0, G.kp_min), (1.0, G.kp_max), (None, G.kp_min + (G.kp_max - G.kp_min) * G.default_effort)):
        grip.hold(0.5, effort)
        grip.send(0.0)
        pos, vel, got_kp, kd, tau = bus.last_gripper_frame()
        assert got_kp == pytest.approx(kp) and kd == G.kd and vel == 0.0 and tau == 0.0
        assert pos == pytest.approx(G.to_motor(0.5))
    grip.move(0.0, 1.0)
    assert grip.effort == 1.0


def test_damp_sends_kp_zero():
    bus, grip = make(start=0.5)
    grip.hold(0.5)
    grip.damp()
    grip.send(0.0)
    _pos, _vel, kp, kd, tau = bus.last_gripper_frame()
    assert grip.mode == "damp" and kp == 0.0 and kd == G.kd and tau == 0.0


def test_link_lost_after_stale_reads():
    bus, grip = make()
    grip.hold(1.0)
    bus.freeze(GRIPPER)
    results = [cycle(bus, grip, i * PERIOD)[1] for i in range(HW.stale_feedback_ticks)]
    assert results[:-1] == [None] * (HW.stale_feedback_ticks - 1) and results[-1] == "link_lost"
    assert "gripper" in grip.fault_detail


def test_link_lost_when_motor_is_silent():
    bus, grip = make()
    bus.silent.add(GRIPPER)
    ok, fault = cycle(bus, grip, 0.0)
    assert ok is False and fault == "link_lost" and "gripper" in grip.fault_detail


def test_over_temperature_names_the_gripper():
    bus, grip = make()
    bus.temps[GRIPPER] = HW.max_temperature_c + 1
    grip.measure()
    assert grip.read(0.0) == "over_temperature:gripper"
    assert grip.temp_c == HW.max_temperature_c + 1 and "gripper" in grip.fault_detail


def test_tracking_error_needs_breach_ticks():
    bus, grip = make(start=1.0)
    grip.hold(1.0)
    cycle(bus, grip, 0.0)
    bus.move_gripper_by_hand(0.6)  # 0.4 from the held command, above max_tracking_error 0.3
    faults = []
    for i in range(HW.tracking_breach_ticks):
        grip.measure()
        faults.append(grip.read(i * PERIOD))
    assert faults[:-1] == [None] * (HW.tracking_breach_ticks - 1)
    assert faults[-1] == "tracking_error:gripper" and "gripper" in grip.fault_detail


def test_tracking_breach_resets_and_is_not_checked_while_damping():
    bus, grip = make(start=1.0)
    grip.hold(1.0)
    bus.move_gripper_by_hand(0.6)
    for _ in range(HW.tracking_breach_ticks - 1):
        grip.measure()
        assert grip.read(0.0) is None
    bus.move_gripper_by_hand(1.0)
    grip.measure()
    assert grip.read(0.0) is None
    bus.move_gripper_by_hand(0.6)
    grip.damp()
    for _ in range(HW.tracking_breach_ticks + 2):
        grip.measure()
        assert grip.read(0.0) is None


def test_move_starts_from_the_measured_opening_not_a_held_command():
    bus, grip = make(start=0.5)
    grip.hold(0.45)  # a squeeze past the contact position
    grip.move(1.0)
    grip.send(0.0)
    assert grip.cmd == pytest.approx(0.5 + G.max_speed * PERIOD)


def test_move_reversal_restarts_from_the_measured_opening():
    bus, grip = make(start=1.0, obj=0.6)
    grip.move(0.0)
    t = 0.0
    for _ in range(200):  # closes onto the object: cmd ends max_lead below the contact
        t += PERIOD
        cycle(bus, grip, t)
    assert grip.cmd == pytest.approx(0.6 - G.max_lead)
    grip.move(1.0)  # open at once
    t += PERIOD
    cycle(bus, grip, t)
    assert grip.cmd >= grip.opening - 1e-9
    assert grip.cmd == pytest.approx(0.6 + G.max_speed * PERIOD)


@pytest.mark.parametrize("start, target", [(1.10, 0.0), (-0.05, 1.0)])
def test_a_move_from_a_reading_outside_0_1_ramps_from_the_reading(start, target):
    # the jaws read past a calibrated end (1.10: wider than open_pos; -0.05: past closed_pos): the first frame is
    # one ramp step from the reading, not a jump from the reading clipped to [0, 1]
    bus, grip = make(start=start)
    assert grip.opening == min(max(start, 0.0), 1.0)  # reported clipped
    grip.move(target)
    grip.send(0.0)
    step = G.max_speed * PERIOD
    assert grip.cmd == pytest.approx(start + (step if target > start else -step))


def test_a_move_from_past_open_toward_1_is_one_step_closing():
    # reading 1.3 (past the open end), target 1.0: that is closing; the lead bound comes from the reading, so the
    # first frame is one ramp step down, not pulled to clipped 1.0 + max_lead in one frame
    bus, grip = make(start=1.3)
    grip.move(1.0)
    grip.send(0.0)
    assert grip.cmd == pytest.approx(1.3 - G.max_speed * PERIOD)


@pytest.mark.parametrize("start, target", [(-0.3, 1.0), (1.3, 0.0)])
def test_the_lead_bound_is_from_the_unclipped_reading(start, target):
    # jaws that do not move, read past a calibrated end: the command never leads that reading by more than
    # max_lead (the clipped reading would let it lead by max_lead plus the distance past the end)
    bus, grip = make(start=start)
    bus.stuck.add(GRIPPER)
    grip.move(target)
    t = 0.0
    for _ in range(100):
        t += PERIOD
        cycle(bus, grip, t)
        assert abs(grip.cmd - start) <= G.max_lead + 1e-9
    assert grip.cmd == pytest.approx(start + (G.max_lead if target > start else -G.max_lead))


def test_a_new_target_on_the_same_side_of_the_reading_past_open_is_no_reversal():
    # reading 1.2 (past open), closing toward 0, then toward 0.8: both below the reading, so the ramp goes on from
    # its command; it does not restart from the reading (a step back up against the direction of travel)
    bus, grip = make(start=1.2)
    bus.stuck.add(GRIPPER)
    step = G.max_speed * PERIOD
    grip.move(0.0)
    cycle(bus, grip, PERIOD)
    assert grip.cmd == pytest.approx(1.2 - step)
    grip.move(0.8)
    cycle(bus, grip, 2 * PERIOD)
    assert grip.cmd == pytest.approx(1.2 - 2 * step)


def test_the_start_check_is_off_unless_a_tolerance_is_given():
    bus, grip = make(start=1.5)  # the fake bus: the node gives no tolerance
    grip.check_start()


@pytest.mark.parametrize("start", [1.16, -0.16, 1.5, -1.0])
def test_the_start_check_refuses_a_reading_past_its_ends_by_more_than_the_tolerance(start):
    bus, grip = make(start=start, start_tol=GRIPPER_START_TOL)
    with pytest.raises(RuntimeError, match="P9") as err:
        grip.check_start()
    assert f"{start:.3f}" in str(err.value) and "recalibrate" in str(err.value)


@pytest.mark.parametrize("start", [1.14, -0.14, 0.0, 0.5, 1.0])
def test_the_start_check_accepts_a_reading_within_the_tolerance(start):
    bus, grip = make(start=start, start_tol=GRIPPER_START_TOL)
    grip.check_start()


def test_the_start_check_refuses_a_reading_that_is_not_a_number():
    bus, grip = make(start=0.5, start_tol=GRIPPER_START_TOL)
    bus.pos[GRIPPER] = float("nan")
    grip.measure()
    with pytest.raises(RuntimeError, match="P9"):
        grip.check_start()


def test_the_start_tolerance_is_0_15():
    assert GRIPPER_START_TOL == 0.15
