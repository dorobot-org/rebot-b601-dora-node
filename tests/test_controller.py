"""ArmController (the hardware layer) against a fake CAN bus: read, drive, exit.

Starting, refusing, latching and releasing belong to the contract core (tests/test_adapter.py); what stays here is
what the hardware layer must do on its own: read and judge the feedback, send what it is told within the joint
velocity and acceleration, and power down safely.
"""

import numpy as np
import pytest
from conftest import FakeClock, hw_variant

from b601_rs_node.bus import GRIPPER, FakeBus
from b601_rs_node.controller import EXIT_BLOCK_S, EXIT_LINES, EXIT_TOTAL_S, FF_RAMP_S, KINDS, ArmController
from b601_rs_node.gripper import GRIPPER_START_TOL, GripperMotor
from b601_rs_node.hwconfig import load_hw_config

from conftest import REPO

HW = load_hw_config(REPO / "config" / "b601_rs.hw.yaml")
LOWER = np.array([-2.5, 0.0, 0.0, -1.39, -1.57, -2.26])
UPPER = np.array([2.5, 2.96, 3.14, 1.57, 1.57, 2.26])
VMAX = np.array([1.0, 1.0, 1.0, 1.5, 1.5, 1.5])
AMAX = VMAX / 0.5
DT = 1.0 / HW.control_hz
START = (0.0, 0.2, 0.3, 0.0, 0.0, 0.0)
REST = (0.0, -0.022, -0.022, 0.0, 0.0, 0.0)  # joints 2 and 3 on their hard stops


def make(start_joints=START, hw=HW, bus=None, gravity=None, **kw):
    clock = FakeClock()
    bus = bus or FakeBus(hw, start_joints=start_joints)
    arm = ArmController(bus, hw, LOWER, UPPER, VMAX, gravity=gravity, clock=clock, sleep=clock.sleep, **kw)
    return bus, arm, clock


# ---------------------------------------------------------------- start and read

def test_read_only_never_enables_or_commands():
    bus, arm, clock = make()
    arm.start(enable=False)
    for i in range(10):
        assert arm.read(i * DT) is None
        arm.drive("hold", np.array(START), i * DT)  # ignored: not enabled
        arm.drive("track", np.array(START) + 0.1, i * DT)
        arm.drive("damp", None, i * DT)
    assert bus.enable_calls == 0 and bus.commands == []
    assert np.allclose(arm.q, START)


def test_enable_holds_measured_position():
    bus, arm, clock = make()
    arm.start(enable=True)
    assert np.allclose(bus.last_command_joints(), START)
    assert all(c[3] > 0.0 for c in bus.commands)


def test_mapping_direction_and_offset_round_trip():
    hw = hw_variant(directions=[1, 1, -1, 1, 1, 1], offsets=[0, 0, 0, 0, 0.2, 0])
    bus, arm, clock = make(start_joints=(0.1, 0.2, 0.3, 0.4, 0.5, 0.6), hw=hw)
    arm.start(enable=False)
    arm.read(0.0)
    assert np.allclose(arm.q, [0.1, 0.2, 0.3, 0.4, 0.5, 0.6])
    assert bus.motor_pos("joint3") == pytest.approx(-0.3)  # direction -1
    assert bus.motor_pos("joint5") == pytest.approx(0.3)  # offset 0.2


def test_start_fails_without_feedback():
    bus = FakeBus(HW, start_joints=START, silent=("joint6",))
    bus, arm, clock = make(bus=bus)
    with pytest.raises(RuntimeError, match="joint6"):
        arm.start(enable=True)
    assert bus.enable_calls == 0


def test_stale_feedback_is_link_lost():
    bus, arm, clock = make()
    arm.start(enable=True)
    bus.freeze("joint4")
    faults = [arm.read(i * DT) for i in range(HW.stale_feedback_ticks)]
    assert faults[:-1] == [None] * (HW.stale_feedback_ticks - 1)
    assert faults[-1] == "link_lost" and "joint4" in arm.fault_detail


def test_missing_feedback_is_link_lost():
    bus, arm, clock = make()
    arm.start(enable=True)
    bus.silent.add("joint1")
    assert arm.read(0.0) == "link_lost"


def test_overtemperature_fault():
    # P3 with gravity feedforward (2026-12-02): MOS temperature rose 29 -> 36 C in 90 s while holding
    assert HW.max_temperature_c == pytest.approx(70.0)
    bus, arm, clock = make()
    arm.start(enable=True)
    bus.temps["joint3"] = 70.5
    assert arm.read(0.0) == "over_temperature:joint3"
    assert "70.5" in arm.fault_detail


def test_tracking_breach_fault():
    bus = FakeBus(HW, start_joints=START, stuck=("joint2",))
    bus, arm, clock = make(bus=bus)
    arm.start(enable=True)
    target = np.array([0.0, 1.2, 0.3, 0.0, 0.0, 0.0])
    fault = None
    for i in range(200):
        fault = arm.read(i * DT)
        if fault:
            break
        arm.drive("track", target, i * DT)
    assert fault == "tracking_error:joint2"


def test_no_tracking_check_while_damped():
    bus = FakeBus(HW, start_joints=START, stuck=("joint2",))
    bus, arm, clock = make(bus=bus)
    arm.start(enable=True)
    bus.move_by_hand("joint2", 1.0)  # far from the last hold command
    for i in range(HW.tracking_breach_ticks + 5):
        arm.drive("damp", None, i * DT)
        assert arm.read(i * DT) is None


# ---------------------------------------------------------------- drive

def test_track_limited_by_velocity_and_acceleration():
    bus, arm, clock = make()
    arm.start(enable=True)
    target = np.array(START) + 1.0
    prev, w_prev, fastest = np.array(START), np.zeros(6), np.zeros(6)
    for i in range(1, 80):
        arm.drive("track", target, i * DT)
        cmd = np.array(bus.last_command_joints())
        w = (cmd - prev) / DT
        assert np.all(np.abs(w) <= VMAX + 1e-9)
        assert np.all(np.abs(w - w_prev) <= AMAX * DT + 1e-9)
        prev, w_prev, fastest = cmd, w, np.maximum(fastest, np.abs(w))
    assert fastest == pytest.approx(VMAX)  # it reached full speed


def test_track_uses_measured_time_not_calls():
    # the same 0.2 s in 20 calls or in 10: the same distance, within the velocity limit
    def run(n):
        bus, arm, clock = make()
        arm.start(enable=True)
        for i in range(1, n + 1):
            arm.drive("track", np.array(START) + 1.0, i * 0.2 / n)
        return np.array(bus.last_command_joints())

    a, b = run(10), run(20)
    assert np.all(np.abs(a - np.array(START)) <= VMAX * 0.2 + 1e-9)
    assert a == pytest.approx(b, abs=0.02)


def test_track_dt_clamped_after_a_stall():
    bus, arm, clock = make()
    arm.start(enable=True)
    arm.drive("track", np.array(START) + 1.0, 0.0)
    before = np.array(bus.last_command_joints())
    arm.drive("track", np.array(START) + 1.0, 5.0)  # 5 s without a cycle: no jump
    jump = np.abs(np.array(bus.last_command_joints()) - before)
    assert np.all(jump <= VMAX * 2.5 * DT + 1e-9)


def test_track_dt_not_clamped_for_a_late_cycle():
    # a cycle 2.4 periods after the last (a missed tick plus jitter) keeps its time: at full speed the command
    # advances vmax * 2.4 periods, it does not lose time
    bus, arm, clock = make()
    arm.start(enable=True)
    target = np.array(START) + 1.0
    for i in range(1, 31):  # 0.6 s: joints 1-3 (1 rad/s, 2 rad/s^2) cruise at full speed, far from braking
        arm.drive("track", target, i * DT)
    before = np.array(bus.last_command_joints())
    arm.drive("track", target, 30 * DT + 2.4 * DT)
    step = np.array(bus.last_command_joints()) - before
    assert step[:3] == pytest.approx(VMAX[:3] * 2.4 * DT, abs=1e-9)


def test_track_clips_within_limit_tolerance():
    # P3 (2026-12-02): joints 2 and 3 rest on their stops a little below the URDF's lower limit 0 (-0.022). A
    # target within limit_tolerance outside a limit is clipped to it; further out it is a programming error
    # (the contract core refuses such setpoints before they get here).
    assert HW.limit_tolerance == pytest.approx(0.03)
    bus, arm, clock = make(start_joints=(0.0, -0.022, -0.001, 0.0, 0.0, 0.0))
    arm.start(enable=True)
    for i in range(1, 60):
        arm.drive("track", np.array([0.0, -0.02, -0.02, 0.0, 0.0, 0.0]), i * DT)
    cmd = bus.last_command_joints()
    assert cmd[1] == pytest.approx(0.0, abs=1e-9) and cmd[2] == pytest.approx(0.0, abs=1e-9)
    with pytest.raises(ValueError, match="joint2"):
        arm.drive("track", np.array([0.0, -0.031, 0.0, 0.0, 0.0, 0.0]), 2.0)
    with pytest.raises(ValueError):
        arm.drive("track", np.array([0.0] * 7), 2.0)
    with pytest.raises(ValueError):
        arm.drive("track", np.array([np.nan, 0.0, 0.0, 0.0, 0.0, 0.0]), 2.0)


def test_track_never_leaves_the_limits_further():
    bus, arm, clock = make(start_joints=(2.45, 0.2, 0.3, 0.0, 0.0, 0.0))
    arm.start(enable=True)
    for i in range(1, 100):
        arm.drive("track", np.array([2.5, 0.2, 0.3, 0.0, 0.0, 0.0]), i * DT)
        assert bus.last_command_joints()[0] <= UPPER[0] + 1e-12


def ramp_in_feedforward(arm, now=0.0):
    """Track in place for longer than FF_RAMP_S: the gravity feedforward is then fully in."""
    t = now
    while t <= now + FF_RAMP_S + 2 * DT:
        arm.drive("track", arm.cmd.copy(), t)
        t += DT
    return t


def test_hold_and_estop_hold_the_target_with_gravity():
    bus, arm, clock = make(gravity=lambda q: np.full(6, 1.0))
    arm.start(enable=True)
    ramp_in_feedforward(arm)
    target = np.array([0.0, -0.022, -0.022, 0.0, 0.0, 0.0])  # a hold may be below a limit (hard stop)
    for kind in ("hold", "estop"):
        arm.drive(kind, target, 0.0)
        assert bus.last_command_joints() == pytest.approx(target)
        assert all(c[3] > 0.0 and c[5] != 0.0 for c in bus.commands[-6:])


def test_damp_drops_feedforward():
    bus, arm, clock = make(gravity=lambda q: np.full(6, 2.0))
    arm.start(enable=True)
    arm.drive("damp", None, 0.0)
    assert all(c[3] == 0.0 and c[4] > 0.0 and c[5] == 0.0 for c in bus.commands[-6:])


def test_none_sends_nothing():
    bus, arm, clock = make()
    arm.start(enable=True)
    n = len(bus.commands)
    arm.drive("none", None, 0.0)
    assert len(bus.commands) == n


def test_hold_adds_gravity_feedforward_clipped_per_motor():
    hw = hw_variant(directions=[1, 1, -1, 1, 1, 1])
    bus, arm, clock = make(hw=hw, gravity=lambda q: np.array([0.0, 20.0, 6.0, 2.0, -5.0, 0.0]))
    arm.start(enable=True)
    t = ramp_in_feedforward(arm)
    arm.drive("hold", np.array(START), t)
    tau = {c[0]: c[5] for c in bus.commands[-6:]}
    # joint2 clipped to its RS06 limit 10; joint3 direction -1; joint5 clipped to its RS00 limit 3
    assert tau == pytest.approx({"joint1": 0.0, "joint2": 10.0, "joint3": -6.0, "joint4": 2.0, "joint5": -3.0,
                                 "joint6": 0.0})


def test_gravity_uses_the_measured_position():
    seen = []
    bus, arm, clock = make(gravity=lambda q: seen.append(np.array(q)) or np.zeros(6))
    arm.start(enable=True)
    arm.drive("hold", np.array(START) + 0.01, 0.0)
    assert np.allclose(seen[-1], START)


def test_no_feedforward_from_enable_until_the_first_track():
    # P6 A1 (2026-12-03): with the full feedforward from enable, the arm resting on its stops rose 0.006-0.008 rad
    # (the model over-estimates gravity there); at rest the stops and friction hold the arm without feedforward
    bus, arm, clock = make(gravity=lambda q: np.full(6, 1.0))
    arm.start(enable=True)
    assert all(c[5] == 0.0 for c in bus.commands)  # the hold sent by enable
    for i in range(50):  # hold and estop before any track: still none
        arm.drive("hold" if i % 2 else "estop", np.array(START), i * DT)
    assert all(c[5] == 0.0 for c in bus.commands)


def test_feedforward_ramps_in_from_the_first_track_and_stays():
    bus, arm, clock = make(gravity=lambda q: np.full(6, 1.0))
    arm.start(enable=True)
    arm.drive("hold", np.array(START), 0.0)
    taus = []
    t = DT
    for _ in range(int(FF_RAMP_S / DT) + 5):
        arm.drive("track", np.array(START), t)
        taus.append(bus.commands[-1][5])
        t += DT
    assert 0.0 < taus[0] <= DT / FF_RAMP_S + 1e-9  # starts small
    assert all(b >= a for a, b in zip(taus, taus[1:]))  # rises, never falls
    assert all(b - a <= DT / FF_RAMP_S + 1e-9 for a, b in zip(taus, taus[1:]))  # at most dt / FF_RAMP_S per cycle
    assert taus[-1] == pytest.approx(1.0)  # fully in after FF_RAMP_S
    for kind in ("hold", "estop"):  # stays in for holds after motion (stop, estop)
        arm.drive(kind, np.array(START), t)
        assert all(c[5] == pytest.approx(1.0) for c in bus.commands[-6:])
        t += DT


def test_enable_again_starts_without_feedforward():
    bus, arm, clock = make(gravity=lambda q: np.full(6, 1.0))
    arm.start(enable=True)
    ramp_in_feedforward(arm)
    n = len(bus.commands)
    arm.enable()
    assert all(c[5] == 0.0 for c in bus.commands[n:])


def test_damp_then_hold_keeps_the_ramped_feedforward():
    bus, arm, clock = make(gravity=lambda q: np.full(6, 1.0))
    arm.start(enable=True)
    t = ramp_in_feedforward(arm)
    arm.drive("damp", None, t)
    arm.drive("hold", np.array(START), t + DT)
    assert all(c[5] == pytest.approx(1.0) for c in bus.commands[-6:])


def test_start_feedforward_ramps_in_without_a_track():
    # tools/hold.py (P2: hold a lifted arm) wants the feedforward without moving
    bus, arm, clock = make(gravity=lambda q: np.full(6, 1.0))
    arm.start(enable=True)
    arm.start_feedforward()
    t = 0.0
    while t <= FF_RAMP_S + 2 * DT:
        arm.drive("hold", np.array(START), t)
        t += DT
    assert all(c[5] == pytest.approx(1.0) for c in bus.commands[-6:])


def test_no_gravity_model_no_feedforward():
    bus, arm, clock = make()
    arm.start(enable=True)
    arm.drive("hold", np.array(START), 0.0)
    assert all(c[5] == 0.0 for c in bus.commands)


def test_unknown_kind_is_an_error():
    bus, arm, clock = make()
    arm.start(enable=True)
    with pytest.raises(ValueError):
        arm.drive("brake", None, 0.0)


# ---------------------------------------------------------------- exit

# a little above the rest pose: joint2 reaches rest (within rest_tolerance of its lower limit 0) while sinking,
# so these tests are about stillness; a lifted arm that never reaches rest is tested further below
SINK_START = (0.0, 0.2, 0.0, 0.0, 0.0, 0.0)


class SinkingBus(FakeBus):
    """The fake arm, but damped (kp 0) joint2 sinks at `rate` rad/s until `until` s on `clock`."""

    def __init__(self, hw, start_joints, clock, rate=0.1, until=2.0):
        super().__init__(hw, start_joints)
        self.clock, self.rate, self.until = clock, rate, until
        self._t = None
        self.disabled_at = None

    def poll(self):
        super().poll()
        t = self.clock()
        if self._t is not None and self.enabled and self._last.get("joint2", (0, 0, 1))[2] == 0.0:
            moving = max(0.0, min(t, self.until) - self._t)
            self.pos["joint2"] -= self.rate * moving
        self._t = t

    def disable_all(self):
        if self.disabled_at is None:
            self.disabled_at = self.clock()
        super().disable_all()


def make_sinking(until):
    clock = FakeClock()
    bus = SinkingBus(HW, SINK_START, clock, until=until)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=True)
    return bus, arm, clock


def test_exit_damps_until_still_then_disables():
    # B3: on exit the arm may be lifted; it is damped down until still (0.005 rad in 0.5 s), then disabled
    bus, arm, clock = make_sinking(until=2.0)
    n = len(bus.commands)
    assert arm.close() == "disabled"
    exit_frames = bus.commands[n:]
    assert exit_frames and all(c[3] == 0.0 and c[4] > 0.0 for c in exit_frames)
    # still = moved < 0.005 rad within 0.5 s: at 0.1 rad/s the last 0.04 s of sinking count as still
    assert 2.4 <= bus.disabled_at <= 2.5 + 3 * DT
    assert bus.motor_pos("joint2") == pytest.approx(SINK_START[1] - 0.2, abs=1e-6)
    assert bus.enabled is False and arm.enabled is False


def test_exit_leaves_damping_if_never_still_after_8_s(capsys):
    # disabling a still-sinking arm would drop it (RobStride MIT keeps the last frame, so the
    # damp frame keeps braking): after 8 s the motors are left damping, not disabled, and the operator is told
    bus, arm, clock = make_sinking(until=1e9)
    n = len(bus.commands)
    assert arm.close() == "damping"
    assert bus.disabled_at is None and bus.enabled is True
    assert 8.0 <= clock() <= 8.0 + 2 * DT
    assert bus.commands[n:] and all(c[3] == 0.0 and c[4] > 0.0 for c in bus.commands[n:])  # damp frames only
    assert bus.commands[-1][3] == 0.0  # the last frame on the motors is a damp frame
    err = capsys.readouterr().err
    assert ("WARNING: arm still sinking after 8 s; motors left damping (kp 0) — support the arm and cut the 48 V "
            "once it rests") in err


def test_interrupted_exit_leaves_damping():
    # a KeyboardInterrupt (or SystemExit) while damping: stillness unknown, the motors are left damping
    bus, arm, clock = make_sinking(until=1e9)
    calls = []

    def sleep(s):
        calls.append(s)
        clock.sleep(s)
        if len(calls) == 10:
            raise KeyboardInterrupt

    arm.sleep = sleep
    with pytest.raises(KeyboardInterrupt):
        arm.close()
    assert bus.disabled_at is None and bus.enabled is True and bus.commands[-1][3] == 0.0


def test_enable_failing_partway_still_disables_and_says_so():
    class HalfEnableBus(FakeBus):
        def enable_all(self):
            super().enable_all()
            raise RuntimeError("enable ack timeout on joint4")  # some motors may be on

    bus, arm, clock = make(bus=HalfEnableBus(HW, start_joints=START))
    with pytest.raises(RuntimeError):
        arm.start(enable=True)
    assert arm.close() == "disabled"  # not "never_enabled": enabling was attempted
    assert bus.enabled is False


class FrozenReadingBus(SinkingBus):
    """The sinking arm, but a frozen joint keeps reporting its last fresh reading (no new feedback arrives) until
    `back` s on the clock; from then on the feedback is fresh again."""

    def __init__(self, *args, back=1e9, **kw):
        super().__init__(*args, **kw)
        self.back = back
        self._seen = {}

    def poll(self):
        super().poll()
        if self.clock() >= self.back:
            self.frozen.clear()

    def state(self, joint):
        st = super().state(joint)
        if joint not in self.frozen:
            self._seen[joint] = st[0]
            return st
        return self._seen.get(joint, st[0]), 0.0, st[2], False


def make_frozen(until, back=1e9):
    clock = FakeClock()
    bus = FrozenReadingBus(HW, SINK_START, clock, until=until, back=back)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=True)
    for j in HW.joints:
        bus.freeze(j)
    return bus, arm, clock


def test_exit_with_link_lost_damps_the_full_max_s():
    # no fresh feedback: the reading is frozen and looks still while the arm may be sinking: damp for max_s
    # stillness never confirmed: left damping, not disabled (as for an arm still sinking)
    bus, arm, clock = make_frozen(until=1e9)
    assert arm.close() == "damping"
    assert 8.0 <= clock() <= 8.0 + 2 * DT
    assert bus.motor_pos("joint2") < SINK_START[1] - 0.7  # it kept sinking all along, unseen
    assert bus.disabled_at is None and bus.enabled is True


def test_exit_judges_stillness_again_once_feedback_is_back():
    # frozen until 3.0 s (the arm came to rest at 1.0 s, unseen); then 0.5 s of fresh, still samples
    bus, arm, clock = make_frozen(until=1.6, back=3.0)
    assert arm.close() == "disabled"
    assert 3.5 - DT <= bus.disabled_at <= 3.5 + 3 * DT


def test_close_read_only_only_disables():
    bus, arm, clock = make()
    arm.start(enable=False)
    assert arm.close() == "never_enabled"
    assert bus.commands == [] and bus.disable_calls >= 1 and clock() == 0.0


class DeadBus(FakeBus):
    def send_mit(self, *args):
        raise OSError("socketcan write failed: Network is down")


def test_close_survives_a_dead_bus_while_damping(capsys):
    # no damp frame goes out: the arm's stillness says nothing (the motors may hold their last hold frame), so
    # it is never judged still; after 8 s the motors are left as they are, never disabled (a bus that only failed
    # for a while would carry the disable and drop a lifted arm; a dead one carries nothing either way)
    bus = DeadBus(HW, start_joints=START)
    bus, arm, clock = make(bus=bus)
    bus.enable_all()  # enabled as start() would have (whose hold frame would already fail here)
    arm.enabled = arm.enable_attempted = True
    assert arm.close() == "damp_failed"
    assert bus.disable_calls == 0 and bus.enabled is True
    assert 8.0 <= clock() <= 8.0 + 2 * DT
    err = capsys.readouterr().err
    assert "Network is down" in err
    assert err.count("bus error while damping on exit") == 1  # reported once, not once per cycle


class FailingDampBus(SinkingBus):
    """The sinking arm; sending a damp frame raises OSError from `t0` s on the clock for `n` frames (one motor's
    send each; n=None: for good)."""

    def __init__(self, *args, t0=1.0, n=1, **kw):
        super().__init__(*args, **kw)
        self.t0, self.n, self.raised = t0, n, 0

    def send_mit(self, joint, pos, vel, kp, kd, tau):
        if kp == 0.0 and self.clock() >= self.t0 and (self.n is None or self.raised < self.n):
            self.raised += 1
            raise OSError(105, "No buffer space available")
        super().send_mit(joint, pos, vel, kp, kd, tau)


def make_failing(until, **kw):
    clock = FakeClock()
    bus = FailingDampBus(HW, SINK_START, clock, until=until, **kw)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=True)
    return bus, arm, clock


def test_a_transient_bus_error_while_damping_never_disables_a_sinking_arm(capsys):
    # final review I1: one OSError 1 s into the exit damping of a lifted, still-sinking arm used to disable it
    bus, arm, clock = make_failing(until=1e9)
    n = len(bus.commands)
    outcome = arm.close()
    assert bus.raised == 1
    assert outcome == "damp_failed" and outcome != "disabled"
    assert bus.disabled_at is None and bus.disable_calls == 0 and bus.enabled is True
    assert 8.0 <= clock() <= 8.0 + 2 * DT  # damped all along, not cut short at 1 s
    later = [c for c in bus.commands[n:] if c[0] == "joint2"]
    assert len(later) > 8.0 / DT * 0.9 and all(c[3] == 0.0 for c in later)  # kept being damped
    assert all(bus.last_kp(j) == 0.0 for j in HW.joints)  # every motor ends on the damp frame
    assert bus.motor_pos("joint2") < SINK_START[1] - 0.7  # it kept sinking (braked), it was never dropped
    err = capsys.readouterr().err
    assert "No buffer space available" in err


def test_a_transient_bus_error_restarts_the_stillness_count():
    # the arm comes to rest at 1.8 s (still at ~2.3 s without the error); an error at 2.0 s: stillness needs
    # 0.5 s of error-free readings after it
    bus, arm, clock = make_failing(until=1.8, t0=2.0)
    assert arm.close() == "disabled"
    assert bus.raised == 1
    assert 2.5 <= bus.disabled_at <= 2.5 + 3 * DT


def test_a_transient_read_error_restarts_the_stillness_count():
    class FailingReadBus(SinkingBus):
        fired = False

        def poll(self):
            if not self.fired and self.clock() >= 2.0:
                self.fired = True
                raise OSError("socketcan read failed")
            super().poll()

    clock = FakeClock()
    bus = FailingReadBus(HW, SINK_START, clock, until=1.8)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=True)
    assert arm.close() == "disabled"
    assert bus.fired and 2.5 <= bus.disabled_at <= 2.5 + 3 * DT


def test_a_persistent_bus_error_leaves_the_motors_damping_after_8_s(capsys):
    bus, arm, clock = make_failing(until=1e9, n=None)
    assert arm.close() == "damp_failed"
    assert 8.0 <= clock() <= 8.0 + 2 * DT
    assert bus.disabled_at is None and bus.disable_calls == 0 and bus.enabled is True
    err = capsys.readouterr().err
    assert err.count("bus error while damping on exit") == 1


def test_damp_failed_sends_the_damp_frame_once_more(capsys):
    # the bus failed from the start to the very end; it works again when close() gives up: the damp frame goes
    # out once more, to every motor
    bus, arm, clock = make_failing(until=1e9, n=None, t0=0.0)
    real_exit_damp = arm.exit_damp

    def exit_damp(*a, **k):
        ok = real_exit_damp(*a, **k)
        bus.n = 0  # the bus is back
        return ok

    arm.exit_damp = exit_damp
    n = len(bus.commands)
    assert arm.close() == "damp_failed"
    assert [c[0] for c in bus.commands[n:]] == list(HW.joints) and all(c[3] == 0.0 for c in bus.commands[n:])
    assert bus.disable_calls == 0


def test_an_unexpected_error_in_exit_damp_leaves_damping(capsys):
    bus, arm, clock = make_sinking(until=1e9)

    def broken(*a, **k):
        raise RuntimeError("bug")

    arm.exit_damp = broken
    n = len(bus.commands)
    assert arm.close() == "damp_failed"
    assert bus.disable_calls == 0 and bus.enabled is True
    assert all(c[3] == 0.0 for c in bus.commands[n:]) and all(bus.last_kp(j) == 0.0 for j in HW.joints)
    assert "bug" in capsys.readouterr().err


class BrokenStderr:
    def __init__(self, exc):
        self.exc = exc

    def write(self, *a):
        raise self.exc

    def flush(self):
        raise self.exc


@pytest.mark.parametrize("exc", [BrokenPipeError(32, "Broken pipe"), ValueError("I/O operation on closed file")])
@pytest.mark.parametrize("case", ["sinking", "bus_error", "dead_bus"])
def test_a_broken_stderr_does_not_decide_what_the_motors_get(monkeypatch, exc, case):
    # after `dora run` died, the node's stderr may be a broken pipe: the warnings must not raise
    if case == "sinking":
        bus, arm, clock = make_sinking(until=1e9)
        expected = "damping"
    elif case == "bus_error":
        bus, arm, clock = make_failing(until=1e9)
        expected = "damp_failed"
    else:
        bus, arm, clock = make(bus=DeadBus(HW, start_joints=START))
        bus.enable_all()
        arm.enabled = arm.enable_attempted = True
        expected = "damp_failed"
    import sys
    monkeypatch.setattr(sys, "stderr", BrokenStderr(exc))
    assert arm.close() == expected
    assert bus.disable_calls == 0 and bus.enabled is True


class NoDisableBus(FakeBus):
    def close(self, disable=True):
        super().close(disable)
        return False  # MotorBridgeBus: disable_all failed (e.g. CAN interface down)


def test_close_reports_a_disable_that_did_not_go_out():
    bus, arm, clock = make(bus=NoDisableBus(HW, start_joints=REST))
    arm.start(enable=True)
    assert arm.close() == "not_disabled"


class InterruptOnceBus(SinkingBus):
    """A KeyboardInterrupt arrives inside the first damp frame, after `after` motors got theirs."""

    def __init__(self, *args, after=2, **kw):
        super().__init__(*args, **kw)
        self.after, self.fired, self._damp_sent = after, False, 0

    def send_mit(self, joint, pos, vel, kp, kd, tau):
        if kp == 0.0 and not self.fired:
            if self._damp_sent == self.after:
                self.fired = True
                raise KeyboardInterrupt
            self._damp_sent += 1
        super().send_mit(joint, pos, vel, kp, kd, tau)


@pytest.mark.parametrize("after", [0, 2, 5])
def test_interrupt_inside_the_damp_frame_still_damps_every_motor(after):
    # the warning says kp 0: every motor must have the damp frame, not some still on their hold frame (kp > 0)
    clock = FakeClock()
    bus = InterruptOnceBus(HW, SINK_START, clock, until=1e9, after=after)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=True)
    with pytest.raises(KeyboardInterrupt):
        arm.close()
    assert bus.fired
    assert all(bus.last_kp(j) == 0.0 for j in HW.joints)
    assert bus.enabled is True and bus.disabled_at is None


class InterruptOnCloseArm(ArmController):
    """An interrupt (Ctrl-C, SIGTERM) arrives at the start of close(), as it can between any two statements: the
    first read of ``enabled`` inside close() raises KeyboardInterrupt."""

    armed = False

    @property
    def enabled(self):
        if self.armed:
            self.armed = False
            raise KeyboardInterrupt
        return self._enabled

    @enabled.setter
    def enabled(self, value):
        self._enabled = value


@pytest.mark.parametrize("enable_fails", [False, True], ids=["read_only", "enable_failed_partway"])
def test_interrupt_during_a_close_without_enabled_motors_sends_no_mit_frame(capsys, enable_fails):
    # never send MIT frames to motors that were not enabled; there is no damping to leave: disable as usual
    class HalfEnableBus(FakeBus):
        def enable_all(self):
            super().enable_all()
            raise RuntimeError("enable ack timeout on joint4")

    clock = FakeClock()
    bus = (HalfEnableBus if enable_fails else FakeBus)(HW, start_joints=START)
    arm = InterruptOnCloseArm(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    if enable_fails:
        with pytest.raises(RuntimeError):
            arm.start(enable=True)
    else:
        arm.start(enable=False)
    n = len(bus.commands)
    arm.armed = True
    with pytest.raises(KeyboardInterrupt):
        arm.close()
    assert not arm.armed  # the interrupt did come inside close()
    assert bus.commands[n:] == []
    assert bus.disable_calls >= 1 and bus.enabled is False
    assert "left damping" not in capsys.readouterr().err


# ---------------------------------------------------------------- exit: lowering, and disable only at rest

LIFTED = (0.96, 0.60, 0.64, 0.56, -0.61, 0.90)  # where P7 A3 left the arm (2026-12-03)
REST_POSE = dict(zip(HW.rest_joints, HW.rest_positions))


def test_the_rest_pose_includes_the_wrist_pitch():
    # P7 A3 rerun: joint 4 held at 0.566 by friction while damped swung down to 0.01 after the disable
    assert REST_POSE == {"joint2": 0.0, "joint3": 0.0, "joint4": 0.0}


def test_joint4_below_its_rest_is_brought_up_to_it():
    start = (0.0, -0.022, -0.022, -0.4, 0.0, 0.0)
    bus, arm, clock = make(start_joints=start)
    arm.start(enable=True)
    assert not arm.at_rest()
    assert arm.close(lower=True) == "disabled"
    assert bus.motor_pos("joint4") == pytest.approx(0.0, abs=1e-3)
    assert bus.motor_pos("joint2") == pytest.approx(-0.022)  # on its stop: not moved


def test_a_still_lifted_arm_is_never_disabled(capsys):
    # P7 A3: damped at shoulder 0.60 / elbow 0.64, friction held the arm (the fake arm does not sink when damped);
    # it counted as still, the disable dropped it. Without lowering it is now left damping.
    bus, arm, clock = make(start_joints=LIFTED)
    arm.start(enable=True)
    n = len(bus.commands)
    assert arm.close() == "not_at_rest"
    assert bus.disable_calls == 0 and bus.enabled is True
    assert bus.commands[n:] and all(c[3] == 0.0 for c in bus.commands[n:])  # damp frames only, no lowering
    err = capsys.readouterr().err
    assert "arm still but not at rest on its stops (joint2 +0.600, joint3 +0.640, joint4 +0.560)" in err


def lowering_frames(bus, n):
    return [c for c in bus.commands[n:] if c[3] > 0.0]


def test_exit_lowers_a_lifted_arm_onto_its_stops_then_disables(capsys):
    bus, arm, clock = make(start_joints=LIFTED)
    arm.start(enable=True)
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    frames = lowering_frames(bus, n)
    assert frames, "no powered lowering"
    by_joint = {j: [c[1] for c in frames if c[0] == j] for j in HW.joints}
    for j, q0 in zip(HW.joints, LIFTED):
        if j in HW.rest_joints:
            xs = by_joint[j]
            rest = REST_POSE[j]
            # joints 2/3 stop at their limit; joint 4 (rest 0 is no limit) may overshoot a hair and come back
            slack = 1e-12 if rest == LOWER[HW.joints.index(j)] else 1e-3
            assert all(b <= a + slack for a, b in zip(xs, xs[1:])), f"{j} never rises"
            assert xs[-1] == pytest.approx(rest, abs=1e-4)  # down to its rest position
            steps = [abs(b - a) / DT for a, b in zip(xs, xs[1:])]
            assert max(steps) <= HW.exit_lower_speed * 1.05  # peak speed
        else:
            assert by_joint[j] == pytest.approx([q0] * len(by_joint[j]))  # the others hold
    damp = bus.commands[n + len(frames):]
    assert damp and all(c[3] == 0.0 for c in damp)  # then damped, then disabled
    assert bus.disable_calls == 1 and bus.enabled is False
    t = clock()
    assert t <= HW.exit_lower_max_s + 2.0
    assert "lowering the arm onto its stops (joint2 +0.600, joint3 +0.640" in capsys.readouterr().out


def test_exit_at_rest_does_not_lower():
    bus, arm, clock = make(start_joints=REST)
    arm.start(enable=True)
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    assert not lowering_frames(bus, n)


def test_exit_lowering_never_raises_a_rest_joint():
    start = (0.0, 0.5, -0.022, 0.0, 0.0, 0.0)  # shoulder lifted, elbow on its stop below the limit
    bus, arm, clock = make(start_joints=start)
    arm.start(enable=True)
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    j3 = [c[1] for c in lowering_frames(bus, n) if c[0] == "joint3"]
    assert j3 and max(j3) <= -0.022 + 1e-12


def test_a_lift_too_large_for_the_budget_is_lowered_part_way_at_the_peak_speed(capsys):
    start = (0.0, 2.9, 3.1, 0.0, 0.0, 0.0)  # far up: 0.3 rad/s within exit_lower_max_s does not reach the stops
    bus, arm, clock = make(start_joints=start)
    arm.start(enable=True)
    n = len(bus.commands)
    assert arm.close(lower=True) == "not_at_rest"  # left damping, lifted: never disabled
    assert bus.disable_calls == 0
    frames = lowering_frames(bus, n)
    assert len(frames) / 6 * DT <= HW.exit_lower_max_s + 2 * DT
    for j in ("joint2", "joint3"):
        xs = [c[1] for c in frames if c[0] == j]
        assert max(abs(b - a) / DT for a, b in zip(xs, xs[1:])) <= HW.exit_lower_speed * 1.05
    assert "only 0.80 rad of it: the arm stays lifted" in capsys.readouterr().out


def test_the_whole_exit_takes_at_most_exit_total_s():
    # worst case: a lowering that ends not at rest (part way), then an arm that never goes still while damped
    clock = FakeClock()
    bus = SinkingBus(HW, (0.0, 2.9, 3.1, 0.0, 0.0, 0.0), clock, until=1e9)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=True)
    assert arm.close(lower=True) == "damping"
    assert clock() <= EXIT_TOTAL_S + 3 * DT
    assert bus.disabled_at is None


def test_exit_lowering_stops_on_a_blocked_joint_and_leaves_damping(capsys):
    # the arm is blocked (joint2 does not follow): tracking_error stops the lowering; damped, not at rest:
    # never disabled
    bus = FakeBus(HW, start_joints=LIFTED, stuck=("joint2",))
    bus2, arm, clock = make(bus=bus)
    arm.start(enable=True)
    assert arm.close(lower=True) == "not_at_rest"
    assert bus.disable_calls == 0 and bus.enabled is True
    assert all(bus.last_kp(j) == 0.0 for j in HW.joints)  # every motor ends on the damp frame
    assert "lowering on exit stopped: the arm does not follow (joint2" in capsys.readouterr().err


def test_exit_lowering_stops_on_a_bus_error_and_never_disables_a_lifted_arm(capsys):
    class FailOnceBus(FakeBus):
        fired = False

        def send_mit(self, joint, pos, vel, kp, kd, tau):
            if kp > 0 and self.enabled and not self.fired and len(self.commands) > 40:
                self.fired = True
                raise OSError("No buffer space available")
            super().send_mit(joint, pos, vel, kp, kd, tau)

    bus = FailOnceBus(HW, start_joints=LIFTED)
    _, arm, clock = make(bus=bus)
    arm.start(enable=True)
    assert arm.close(lower=True) == "not_at_rest"
    assert bus.disable_calls == 0 and bus.enabled is True
    assert "lowering on exit stopped by an error" in capsys.readouterr().err


def test_interrupt_while_lowering_leaves_damping():
    class InterruptBus(FakeBus):
        fired = False

        def send_mit(self, joint, pos, vel, kp, kd, tau):
            super().send_mit(joint, pos, vel, kp, kd, tau)
            if kp > 0 and self.enabled and not self.fired and len(self.commands) > 60:
                self.fired = True
                raise KeyboardInterrupt

    bus = InterruptBus(HW, start_joints=LIFTED)
    _, arm, clock = make(bus=bus)
    arm.start(enable=True)
    with pytest.raises(KeyboardInterrupt):
        arm.close(lower=True)
    assert bus.disable_calls == 0 and bus.enabled is True
    assert all(bus.last_kp(j) == 0.0 for j in HW.joints)


class FloorBus(FakeBus):
    """joint2 cannot go below `floor` (a hand, or something, under the arm)."""

    def __init__(self, hw, start_joints, floor):
        super().__init__(hw, start_joints)
        self.floor = floor

    def poll(self):
        super().poll()
        self.pos["joint2"] = max(self.pos["joint2"], self.cfg["joint2"].to_motor(self.floor))


def test_a_blocked_lowering_stops_within_exit_block_s(capsys):
    # review I3: blocked 0.2 rad above its stop (below max_tracking_error) the arm used to be pressed for seconds
    bus = FloorBus(HW, LIFTED, floor=0.2)
    _, arm, clock = make(bus=bus)
    arm.start(enable=True)
    n = len(bus.commands)
    assert arm.close(lower=True) == "not_at_rest"
    pressing = [c for c in lowering_frames(bus, n) if c[0] == "joint2" and c[1] < 0.2 - 0.02]
    assert len(pressing) * DT <= EXIT_BLOCK_S + 0.3  # pressed below the obstacle only briefly
    assert "the arm does not follow (joint2" in capsys.readouterr().err


def test_exit_during_motion_stops_the_command_and_never_raises_or_returns():
    # review I1: the lowering used to carry the motion on (+0.24 rad), then swing back; joints 2/3 rose first
    bus, arm, clock = make(start_joints=REST)
    arm.start(enable=True)
    target = np.array([1.5, 1.5, 1.5, 1.4, 1.4, 1.4])
    t = 0.0
    for _ in range(40):  # mid-move, at speed
        arm.drive("track", target, t)
        arm.read(t)
        t += DT
    clock.t = t
    at_exit = arm.cmd.copy()
    assert np.all(np.abs(arm._w) > 0.1)  # moving
    n = len(bus.commands)
    arm.close(lower=True)
    frames = lowering_frames(bus, n)
    for k, j in enumerate(HW.joints):
        xs = [c[1] for c in frames if c[0] == j]
        if j in HW.rest_joints:
            assert max(xs) <= at_exit[k] + 1e-9  # never above where it was at the exit
        else:
            assert xs == pytest.approx([at_exit[k]] * len(xs))  # stopped where the command was: no overshoot


def test_exit_after_damping_starts_from_the_measured_position():
    # review I2: after a released hardware fault (damped, the arm sank) the command is stale, far above the arm
    bus, arm, clock = make(start_joints=LIFTED)
    arm.start(enable=True)
    arm.drive("damp", None, 0.0)
    sunk = (0.80, 0.30, 0.34, 0.40, -0.45, 0.75)  # every joint away from its stale command
    for j, q in zip(HW.joints, sunk):
        bus.move_by_hand(j, q)
    arm.read(DT)
    n = len(bus.commands)
    arm.exit_lower()
    frames = lowering_frames(bus, n)
    for k, j in enumerate(HW.joints):
        xs = [c[1] for c in frames if c[0] == j]
        assert max(abs(x - sunk[k]) for x in xs) <= 0.0 + 1e-9 or j in HW.rest_joints, f"{j} jumped toward the stale command"
        assert max(xs) <= sunk[k] + 1e-9, f"{j} rose toward the stale command"


def test_a_reading_far_below_the_limit_is_not_at_rest(capsys):
    bus, arm, clock = make(start_joints=(0.0, -0.5, -0.022, 0.0, 0.0, 0.0))  # a wrong mapping, not rest
    arm.start(enable=True)
    assert not arm.at_rest()
    assert arm.close(lower=True) == "not_at_rest"
    assert "WARNING: lowering on exit skipped: a rest joint reads below its stops" in capsys.readouterr().err


def test_the_lowering_reports_its_largest_error(capsys):
    bus, arm, clock = make(start_joints=LIFTED)
    arm.start(enable=True)
    assert arm.close(lower=True) == "disabled"
    assert "closest to its block limit: joint1 0.000 of 0.15 rad" in capsys.readouterr().out


def test_the_block_limit_is_the_same_pressing_torque_per_joint():
    bus, arm, clock = make()
    assert list(arm._block_err) == pytest.approx([0.15, 0.08, 0.08, 0.15, 0.15, 0.15])  # kp 50 / 150 / 150 / 50...


def test_a_rest_pose_outside_the_limits_is_refused():
    from dataclasses import replace

    hw = replace(HW, rest_positions=(0.0, 0.0, -2.0))  # joint4 below its lower limit -1.39
    with pytest.raises(ValueError, match="rest_pose outside the joint limits: joint4"):
        ArmController(FakeBus(hw, START), hw, LOWER, UPPER, VMAX)


# ---------------------------------------------------------------- gripper (motor 7): read, held, disabled with the arm

G = HW.gripper


def make_gripper(start_joints=START, opening=1.0, obj=None, silent=(), bus_cls=FakeBus, start_tol=None):
    """The arm with the gripper on motor 7 (the fake gripper at ``opening``; ``obj``: an object a closing gripper
    stops at; ``start_tol``: the enable's calibration check, as the node sets it on the real bus)."""
    clock = FakeClock()
    bus = bus_cls(HW, start_joints, silent=silent, gripper_start=opening, gripper_object=obj)
    grip = GripperMotor(bus, G, HW.max_temperature_c, HW.stale_feedback_ticks, HW.tracking_breach_ticks, period=DT,
                        start_tol=start_tol)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep, gripper=grip)
    return bus, arm, grip, clock


def gripper_frames(bus, n=0):
    return [c for c in bus.commands[n:] if c[0] == GRIPPER]


def opening_of(frame):
    """The opening a frame (joint, pos, vel, kp, kd, tau) commands."""
    return G.to_opening(frame[1])


def control_cycles(arm, clock, n, joints):
    """``n`` control cycles as the node runs them (read, then drive), the arm held at ``joints``; ``clock`` is the
    control time."""
    for _ in range(n):
        clock.t += DT
        arm.read(clock.t)
        arm.drive("hold", np.array(joints), clock.t)


def cycles_to(opening):
    """Control cycles of closing from fully open after which the measured opening is ``opening`` (at the config's
    max_speed; the measurement trails the command by one cycle)."""
    return 1 + round((1.0 - opening) / (G.max_speed * DT))


def close_gripper_to(arm, grip, clock, cycles, joints=LIFTED):
    """The gripper commanded to close (toward 0) from fully open, for ``cycles`` control cycles."""
    grip.move(0.0)
    control_cycles(arm, clock, cycles, joints)


def test_gripper_silent_at_start_enables_nothing():
    # B601_GRIPPER=1 with motor 7 silent at start: no motor is enabled, the error names the gripper
    bus, arm, grip, clock = make_gripper(silent=(GRIPPER,))
    with pytest.raises(RuntimeError, match="no feedback from gripper"):
        arm.start(enable=True)
    assert bus.enable_calls == 0 and bus.commands == []
    assert arm.close() == "never_enabled" and bus.commands == []
    # read only first, then motor 7 falls silent before the enable: refused the same way
    bus, arm, grip, clock = make_gripper()
    arm.start(enable=False)
    bus.silent.add(GRIPPER)
    with pytest.raises(RuntimeError, match="no feedback from gripper"):
        arm.enable()
    assert bus.enable_calls == 0 and bus.commands == []


@pytest.mark.parametrize("opening", [1.3, -0.2])
def test_a_gripper_reading_past_its_ends_enables_nothing(opening):
    # with the real bus's check: motor 7 reads past a calibrated end by more than the tolerance (the config does
    # not match the gripper): no motor is enabled and nothing is sent, the error says to recalibrate in P9
    bus, arm, grip, clock = make_gripper(opening=opening, start_tol=GRIPPER_START_TOL)
    with pytest.raises(RuntimeError, match="P9"):
        arm.start(enable=True)
    assert bus.enable_calls == 0 and bus.commands == []
    assert arm.enable_attempted is False and arm.enabled is False
    assert arm.close() == "never_enabled" and bus.commands == []
    # read only first (as P9 itself reads motor 7), then the enable: refused the same way
    bus, arm, grip, clock = make_gripper(opening=opening, start_tol=GRIPPER_START_TOL)
    arm.start(enable=False)
    with pytest.raises(RuntimeError, match="P9"):
        arm.enable()
    assert bus.enable_calls == 0 and bus.commands == []


def test_a_gripper_reading_within_the_tolerance_enables_and_holds_there():
    bus, arm, grip, clock = make_gripper(opening=1.1, start_tol=GRIPPER_START_TOL)
    arm.start(enable=True)
    assert bus.enable_calls == 1
    assert opening_of(gripper_frames(bus)[-1]) == pytest.approx(1.1)  # held at the reading, unclipped


def test_the_gripper_stale_count_starts_from_zero_at_start():
    # the seed reads of start and enable (answers that are not fresh, e.g. to the disable frames of a read) are not
    # carried into the run: as for the joints, link_lost needs stale_feedback_ticks stale reads after the enable
    bus, arm, grip, clock = make_gripper()
    bus.freeze(GRIPPER)
    arm.start(enable=True)  # two seed reads (start, enable), neither fresh
    faults = []
    for _ in range(HW.stale_feedback_ticks):
        clock.t += DT
        assert arm.read(clock.t) is None  # the arm's own feedback is fresh
        faults.append(arm.gripper_fault)
    assert faults == [None] * (HW.stale_feedback_ticks - 1) + ["link_lost"]
    assert "no fresh feedback from gripper" in grip.fault_detail


def test_enable_holds_the_gripper_where_measured():
    bus, arm, grip, clock = make_gripper(opening=0.7)
    arm.start(enable=True)
    frames = gripper_frames(bus)
    assert len(frames) == 1  # no motion at start: motor 7 holds where it is
    assert opening_of(frames[0]) == pytest.approx(0.7) and frames[0][3] > 0.0
    assert bus.commands[-1][0] == GRIPPER and grip.mode == "hold"  # after the arm's hold


@pytest.mark.parametrize("opening", [1.10, -0.05])
def test_enable_holds_a_reading_outside_0_1_where_it_is(opening):
    # the jaws read past a calibrated end (1.10: wider than open_pos; -0.05: past closed_pos): the hold from enable
    # on is the reading itself, not the reading clipped to [0, 1], so enabling does not move motor 7
    bus, arm, grip, clock = make_gripper(opening=opening)
    at = bus.gripper_motor_pos()
    arm.start(enable=True)
    control_cycles(arm, clock, 25, START)
    assert bus.gripper_motor_pos() == pytest.approx(at, abs=1e-12)
    frames = gripper_frames(bus)
    assert len(frames) == 26 and all(f[1] == pytest.approx(at, abs=1e-12) and f[3] > 0.0 for f in frames)
    assert grip.opening == min(max(opening, 0.0), 1.0) and arm.gripper_fault is None  # reported clipped


@pytest.mark.parametrize("opening", [1.5, -0.4])
def test_a_hold_at_a_reading_far_outside_0_1_is_no_tracking_error(opening):
    # further outside than max_tracking_error (0.3), jaws that cannot move (stuck): a hold at the reading clipped
    # to [0, 1] would be tracking_error:gripper at boot; the hold is the reading itself, its tracking error 0
    bus, arm, grip, clock = make_gripper(opening=opening)
    bus.stuck.add(GRIPPER)
    arm.start(enable=True)
    for _ in range(2 * HW.tracking_breach_ticks):
        clock.t += DT
        assert arm.read(clock.t) is None and arm.gripper_fault is None
        arm.drive("hold", np.array(START), clock.t)
    assert grip.mode == "hold" and grip.cmd == pytest.approx(opening)


def test_every_drive_sends_a_gripper_frame():
    bus, arm, grip, clock = make_gripper(opening=0.7)
    arm.start(enable=False)
    for kind in KINDS:  # read only: nothing to any motor
        arm.drive(kind, None if kind in ("damp", "none") else np.array(START), 0.0)
    assert bus.commands == []
    arm.enable()
    grip.move(0.0)
    t = 0.0
    for kind in ("hold", "track", "estop", "damp", "hold"):
        t += DT
        n = len(bus.commands)
        arm.drive(kind, None if kind == "damp" else np.array(START), t)
        assert [c[0] for c in bus.commands[n:]] == list(HW.joints) + [GRIPPER]  # one gripper frame, after the arm's
        assert bus.commands[-1][3] > 0.0  # the gripper keeps its own setting: the arm damping does not damp it
    assert grip.cmd == pytest.approx(0.7 - 5 * G.max_speed * DT)  # its move went on, one step per drive
    n = len(bus.commands)
    arm.drive("none", None, t + DT)
    assert bus.commands[n:] == []


class DisableRecordingBus(FakeBus):
    """Records how many frames had been sent when the motors were disabled."""

    frames_at_disable = None

    def disable_all(self):
        if self.frames_at_disable is None:
            self.frames_at_disable = len(self.commands)
        super().disable_all()


@pytest.mark.parametrize("obj", [None, 0.6], ids=["free", "on_an_object"])
def test_stop_while_closing_holds_through_the_exit(obj):
    # dora's STOP while the gripper is closing (free, or pressing on an object with its command
    # max_lead ahead): through the whole exit (lowering, then damping) it holds where it was measured, it does not
    # keep closing, it does not open; it is disabled with the other motors, only once the arm is at rest (rule 4)
    bus, arm, grip, clock = make_gripper(start_joints=LIFTED, opening=1.0, obj=obj, bus_cls=DisableRecordingBus)
    arm.start(enable=True)
    close_gripper_to(arm, grip, clock, cycles_to(0.6) + (0 if obj is None else 19))  # on the object: then pressing
    assert grip.opening == pytest.approx(0.6) and grip.cmd < grip.opening - 0.01  # closing: the command leads
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    arm_frames = [c for c in bus.commands[n:] if c[0] != GRIPPER]
    frames = gripper_frames(bus, n)
    assert any(c[3] > 0.0 for c in arm_frames) and any(c[3] == 0.0 for c in arm_frames)  # lowered, then damped
    assert len(frames) == len(arm_frames) / len(HW.joints)  # one gripper frame with every arm frame, all along
    for f in frames:
        assert opening_of(f) == pytest.approx(0.6, abs=G.max_speed * DT) and f[3] > 0.0
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(0.6, abs=G.max_speed * DT)
    assert bus.disable_calls == 1 and bus.frames_at_disable == len(bus.commands)  # the disable last: no frame after
    assert arm.at_rest()


@pytest.mark.parametrize("opening, target", [(1.10, 0.0), (-0.05, 1.0)])
def test_stop_while_moving_from_a_reading_outside_0_1_holds_there_through_the_exit(opening, target):
    # a move from a reading past a calibrated end ramps from the reading; dora's STOP two cycles in: through the
    # whole exit the gripper holds where it was measured then (still outside [0, 1]), not that reading clipped, so
    # motor 7 does not move from the stop to the disable
    bus, arm, grip, clock = make_gripper(start_joints=LIFTED, opening=opening, bus_cls=DisableRecordingBus)
    arm.start(enable=True)
    grip.move(target)
    control_cycles(arm, clock, 2, LIFTED)
    stopped = bus.gripper_motor_pos()
    step = G.max_speed * DT
    assert G.to_opening(stopped) == pytest.approx(opening + (step if target > opening else -step))  # one step
    assert grip.raw_opening == pytest.approx(G.to_opening(stopped))  # measured there, outside [0, 1]
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    frames = gripper_frames(bus, n)
    assert len(frames) > 25 and all(f[1] == pytest.approx(stopped, abs=1e-12) and f[3] > 0.0 for f in frames)
    assert bus.gripper_motor_pos() == pytest.approx(stopped, abs=1e-12)
    assert bus.disable_calls == 1 and bus.frames_at_disable == len(bus.commands)


def test_arm_not_at_rest_leaves_the_gripper_holding(capsys):
    # still but lifted (friction): the arm is left damping, nothing is disabled, the gripper keeps holding
    bus, arm, grip, clock = make_gripper(start_joints=LIFTED, opening=1.0)
    arm.start(enable=True)
    close_gripper_to(arm, grip, clock, cycles_to(0.6))
    assert arm.close() == "not_at_rest"
    assert bus.disable_calls == 0 and bus.enabled is True
    assert all(bus.last_kp(j) == 0.0 for j in HW.joints)
    pos, _vel, kp, _kd, _tau = bus.last_gripper_frame()
    assert kp > 0.0 and G.to_opening(pos) == pytest.approx(0.6) and grip.mode == "hold"
    assert bus.commands[-1][0] == GRIPPER
    assert "joints left damping (kp 0), gripper holding, not disabled" in capsys.readouterr().err


class InterruptAtBus(FakeBus):
    """A KeyboardInterrupt instead of frame number ``at`` (counting every frame sent), once."""

    at = None

    def send_mit(self, joint, pos, vel, kp, kd, tau):
        if self.at is not None and len(self.commands) == self.at:
            self.at = None
            raise KeyboardInterrupt
        super().send_mit(joint, pos, vel, kp, kd, tau)


def test_interrupted_exit_sends_the_gripper_hold_once_more(capsys):
    # an interrupt in the exit's first drive, before the gripper's frame: motor 7 would be left on its last closing
    # frame; it gets its hold (where measured) once more, after the arm's damp frames, and nothing is disabled
    bus, arm, grip, clock = make_gripper(start_joints=LIFTED, opening=1.0, bus_cls=InterruptAtBus)
    arm.start(enable=True)
    close_gripper_to(arm, grip, clock, cycles_to(0.6))
    assert G.to_opening(bus.last_gripper_frame()[0]) == pytest.approx(0.6 - G.max_speed * DT)  # the last closing frame
    bus.at = len(bus.commands) + len(HW.joints) - 1  # the arm's last frame of the exit's first drive
    with pytest.raises(KeyboardInterrupt):
        arm.close(lower=True)
    assert bus.at is None  # the interrupt did come
    assert bus.disable_calls == 0 and bus.enabled is True
    assert all(bus.last_kp(j) == 0.0 for j in HW.joints)
    pos, _vel, kp, _kd, _tau = bus.last_gripper_frame()
    assert kp > 0.0 and G.to_opening(pos) == pytest.approx(0.6)
    assert bus.commands[-1][0] == GRIPPER
    assert "interrupted while damping on exit; joints left damping (kp 0), gripper holding" in capsys.readouterr().err


class FailingDampGripperBus(FakeBus):
    """Every damp frame (kp 0) to a joint raises OSError while ``failing``."""

    failing = True

    def send_mit(self, joint, pos, vel, kp, kd, tau):
        if self.failing and joint != GRIPPER and kp == 0.0:
            raise OSError(105, "No buffer space available")
        super().send_mit(joint, pos, vel, kp, kd, tau)


def test_damp_failed_sends_the_gripper_frame_once_more():
    # the bus fails through the whole exit damping and works again when close() gives up: the damp frame goes out
    # once more to every joint, then the gripper's hold; nothing is disabled
    bus, arm, grip, clock = make_gripper(start_joints=REST, opening=0.5, bus_cls=FailingDampGripperBus)
    arm.start(enable=True)
    real_exit_damp = arm.exit_damp

    def exit_damp(*a, **k):
        ok = real_exit_damp(*a, **k)
        bus.failing = False  # the bus is back
        return ok

    arm.exit_damp = exit_damp
    n = len(bus.commands)
    assert arm.close() == "damp_failed"
    assert [c[0] for c in bus.commands[n:]] == list(HW.joints) + [GRIPPER]
    assert all(c[3] == 0.0 for c in bus.commands[n:-1]) and bus.commands[-1][3] > 0.0
    assert opening_of(bus.commands[-1]) == pytest.approx(0.5)
    assert bus.disable_calls == 0


def test_read_judges_the_gripper_apart_from_the_arm():
    bus, arm, grip, clock = make_gripper(opening=0.5)
    arm.start(enable=True)
    assert arm.read(0.0) is None and arm.gripper_fault is None
    bus.silent.add(GRIPPER)
    assert arm.read(DT) is None  # the arm is well: motor 7 missing is the gripper's fault
    assert arm.gripper_fault == "link_lost" and "gripper" in grip.fault_detail
    bus.temps["joint3"] = HW.max_temperature_c + 1
    assert arm.read(2 * DT) == "over_temperature:joint3" and arm.gripper_fault == "link_lost"  # each its own
    bus.silent.clear()
    bus.temps.clear()
    assert arm.read(3 * DT) is None and arm.gripper_fault is None


def test_without_gripper_nothing_changes():
    # motor 7 on the bus (here silent) is never read nor sent a frame by an arm without a gripper
    bus = FakeBus(HW, LIFTED, silent=(GRIPPER,), gripper_start=0.5)
    _, arm, clock = make(bus=bus)
    assert arm.gripper is None
    arm.start(enable=True)
    control_cycles(arm, clock, 10, LIFTED)
    assert arm.gripper_fault is None
    assert arm.close(lower=True) == "disabled"
    assert bus.commands and gripper_frames(bus) == []
    assert all(arm.exit_line(outcome) == EXIT_LINES[outcome] for outcome in EXIT_LINES)  # the lines verbatim


def test_a_squeeze_hold_is_kept_through_the_exit_until_the_disable_at_rest():
    # a hold past the contact (the squeeze after blocked) is not a move: close() keeps its command and kp through
    # the lowering and the damping, so a held object is let go at the rest pose (rule 4), not during the lowering
    bus, arm, grip, clock = make_gripper(start_joints=LIFTED, opening=0.4, obj=0.4, bus_cls=DisableRecordingBus)
    arm.start(enable=True)
    grip.hold(0.35)
    control_cycles(arm, clock, 5, LIFTED)
    kp = bus.last_gripper_frame()[2]
    assert grip.opening == pytest.approx(0.4) and kp > 0.0  # squeezing the object
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    arm_frames = [c for c in bus.commands[n:] if c[0] != GRIPPER]
    frames = gripper_frames(bus, n)
    assert any(c[3] > 0.0 for c in arm_frames) and any(c[3] == 0.0 for c in arm_frames)  # lowered, then damped
    assert len(frames) == len(arm_frames) / len(HW.joints)
    assert all(opening_of(f) == pytest.approx(0.35) and f[3] == kp for f in frames)
    assert grip.mode == "hold" and grip.cmd == pytest.approx(0.35)
    assert bus.disable_calls == 1 and bus.frames_at_disable == len(bus.commands) and arm.at_rest()


class FaultAtBus(FakeBus):
    """From poll number ``at`` on (counting every poll), ``motor`` overheats (``how`` "hot") or falls silent."""

    at = motor = how = None

    def poll(self):
        super().poll()
        if self.at is not None and self._tick >= self.at:
            if self.how == "hot":
                self.temps[self.motor] = HW.max_temperature_c + 10.0
            else:
                self.silent.add(self.motor)


def lower_until_a_fault(motor, how, after=10):
    """close(lower=True) of the LIFTED arm with the gripper holding at 0.5; ``motor`` faults (``how``) at the
    ``after``-th read of the lowering. Returns bus, grip, outcome and the frames of the exit."""
    bus, arm, grip, clock = make_gripper(start_joints=LIFTED, opening=0.5, bus_cls=FaultAtBus)
    arm.start(enable=True)
    bus.motor, bus.how, bus.at = motor, how, bus._tick + after
    n = len(bus.commands)
    outcome = arm.close(lower=True)
    return bus, grip, outcome, bus.commands[n:]


@pytest.mark.parametrize("how", ["hot", "silent"])
def test_a_gripper_fault_while_lowering_stops_it_as_an_arm_fault_and_damps_the_gripper(how, capsys):
    # a gripper fault damps the arm and the gripper (rule 2 of the README's "The gripper"), fail-closed: the lowering
    # stops at the same read as for a fault of joint 3, and the gripper damps (kp 0) from the next frame on; the
    # arm, still lifted, is left damping, nothing is disabled
    _, _, _, arm_ref = lower_until_a_fault("joint3", how)
    capsys.readouterr()
    bus, grip, outcome, frames = lower_until_a_fault(GRIPPER, how)
    lowering = [c for c in frames if c[0] != GRIPPER and c[3] > 0.0]
    assert lowering and len(lowering) == len([c for c in arm_ref if c[0] != GRIPPER and c[3] > 0.0])
    assert len(lowering) == 10 * len(HW.joints)  # stopped at the fault's read
    kps = [c[3] for c in frames if c[0] == GRIPPER]
    assert all(k > 0.0 for k in kps[:10]) and kps[10:] and all(k == 0.0 for k in kps[10:])  # held, then damped
    assert grip.mode == "damp" and bus.last_gripper_frame()[2] == 0.0
    assert outcome == "not_at_rest" and bus.disable_calls == 0 and bus.enabled is True
    err = capsys.readouterr().err
    fault = "over_temperature:gripper" if how == "hot" else "link_lost"
    assert f"lowering on exit stopped: {fault} (" in err and "gripper" in err.split("lowering on exit stopped")[1]
    assert f"gripper fault on exit: {fault}" in err
    assert "joints left damping (kp 0), gripper damping, not disabled" in err


def test_a_gripper_fault_while_damping_on_exit_damps_the_gripper(capsys):
    # the arm at rest (no lowering): the gripper faults while the arm damps; it damps, the arm's damping goes on and
    # it is disabled at rest as usual, the gripper with it
    bus, arm, grip, clock = make_gripper(start_joints=REST, opening=0.5, bus_cls=FaultAtBus)
    arm.start(enable=True)
    bus.motor, bus.how, bus.at = GRIPPER, "hot", bus._tick + 3
    n = len(bus.commands)
    assert arm.close(lower=True) == "disabled"
    held = [c[3] > 0.0 for c in gripper_frames(bus, n)]
    assert held == sorted(held, reverse=True) and True in held and False in held  # held, then damped to the end
    assert grip.mode == "damp" and bus.disable_calls == 1
    assert "gripper fault on exit: over_temperature:gripper" in capsys.readouterr().err


def test_exit_lines_say_what_the_gripper_is_left_doing():
    bus, arm, grip, clock = make_gripper()
    arm.start(enable=True)
    assert arm.exit_line("damping") == ("WARNING: joints left damping (kp 0), gripper holding, not disabled: support "
                                        "the arm and cut the 48 V once it rests", True)
    grip.damp()
    assert ("arm not at rest on its stops: joints left damping (kp 0), gripper damping, not disabled — support the "
            "arm") in arm.exit_line("not_at_rest")[0]
    for outcome in ("disabled", "never_enabled", "not_disabled", "damp_failed"):  # nothing said about damping
        assert arm.exit_line(outcome) == EXIT_LINES[outcome]
