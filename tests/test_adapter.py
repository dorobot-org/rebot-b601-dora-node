"""B601Adapter (contract v1, setpoint mode) on the fake arm: SetpointAdapterCore decides, ArmController carries it out.

Time is injected (``now`` and a FakeClock); nothing here touches CAN.
"""

import numpy as np
import pytest
from conftest import ARM, FakeClock

from b601_rs_node.adapter import B601Adapter, make_core
from b601_rs_node.bus import FakeBus, MotorBridgeBus
from b601_rs_node.controller import ArmController
from b601_rs_node.hwconfig import load_hw_config
from conftest import REPO
from dora_moveit.controller.messages import ChainTarget, Setpoint
from dora_moveit.description.arm import load_arm_description

HW = load_hw_config(REPO / "config" / "b601_rs.hw.yaml")
DESC = load_arm_description(ARM)
CHAIN = DESC.chains[0].name
NAMES = tuple(j.name for j in DESC.chains[0].joints)
LOWER = np.array([j.lower for j in DESC.chains[0].joints])
UPPER = np.array([j.upper for j in DESC.chains[0].joints])
VMAX = np.array([j.velocity for j in DESC.chains[0].joints])
AMAX = VMAX / 0.5  # the description has no accelerations: full speed in 0.5 s (B4)
PERIOD = 1.0 / HW.control_hz
START = (0.0, 0.2, 0.3, 0.0, 0.0, 0.0)


def make(start=START, enabled=True, bus=None, gravity=None, mono_ns=None, **bus_kw):
    clock = FakeClock()
    bus = bus or FakeBus(HW, start_joints=start, **bus_kw)
    kw = {} if mono_ns is None else {"mono_ns": mono_ns}
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, gravity=gravity, clock=clock, sleep=clock.sleep, **kw)
    arm.start(enable=enabled)
    adapter = B601Adapter(arm, make_core(DESC), CHAIN, enabled, wall=clock)
    return bus, arm, adapter, clock


def sp(q, seq=1, expires_in=0.5):
    return Setpoint(seq, expires_in, {CHAIN: ChainTarget(NAMES, tuple(float(x) for x in q))})


def cycles(adapter, clock, seconds, setpoint=None):
    """Tick every control period for `seconds`; with `setpoint`, send it before each tick. Returns the last tick."""
    out = None
    for _ in range(int(round(seconds / PERIOD))):
        if setpoint is not None:
            adapter.on_setpoint(sp(setpoint), clock())
        out = adapter.tick(clock()) or out
        clock.sleep(PERIOD)
    return out


def last_cmd(bus):
    return np.array(bus.last_command_joints())


# ---------------------------------------------------------------- control cycle and tracking

def test_fast_ticks_do_not_speed_up():
    # L1 ticks every 10 ms; the B601 control rate is 50 Hz: one MIT command per motor per control cycle, and the
    # command never moves faster than the description's velocity (measured time, not tick count)
    bus, arm, ad, clock = make()
    ad.on_setpoint(sp(START), clock())  # first hold where the arm is
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.tick(clock())
    start_cmd = last_cmd(bus)
    target = np.array(START) + np.array([1.0, 1.0, 1.0, 1.0, 1.0, 1.0])
    for i in range(100):  # 1 s of 10 ms ticks
        clock.t = 1.0 + i * 0.01
        n = len(bus.commands)
        ad.on_setpoint(sp(target, seq=2 + i, expires_in=0.1), clock())
        out = ad.tick(clock())
        sent = len(bus.commands) - n
        assert sent in (0, len(HW.motors))
        assert (out is None) == (sent == 0)
        if sent:
            assert sorted(c[0] for c in bus.commands[-sent:]) == sorted(HW.joints)
    moved = np.abs(last_cmd(bus) - start_cmd)
    assert np.all(moved <= VMAX * 1.0 + 1e-6)
    assert np.all(moved > 0.3)  # it did move toward the target


def test_tick_returns_none_between_control_cycles():
    bus, arm, ad, clock = make()
    assert ad.tick(0.0) is not None
    assert ad.tick(0.010) is None
    assert ad.tick(0.75 * PERIOD) is not None  # up to a quarter period early still counts as the next cycle
    assert ad.tick(0.75 * PERIOD + 0.010) is None


def test_jittered_20ms_ticks_run_almost_every_cycle():
    # the dataflows tick every 20 ms; dora delivers them 0-3 ms late: (nearly) every tick must be a cycle
    bus, arm, ad, clock = make()
    rng = np.random.default_rng(1)
    times = [k * 0.020 + rng.uniform(0.0, 0.003) for k in range(500)]  # 10 s
    ran = [ad.tick(t) is not None for t in times]
    assert sum(ran) >= 0.98 * len(times)


def test_10ms_ticks_give_20ms_cycles():
    bus, arm, ad, clock = make()
    cycle_times = [k * 0.010 for k in range(1000) if ad.tick(k * 0.010) is not None]
    gaps = np.diff(cycle_times)
    assert np.all(gaps >= 0.015 - 1e-9)  # never two cycles within 15 ms
    assert np.all(np.abs(gaps - 0.020) <= 0.010 + 1e-9)  # every 20 ms, +- one tick


def test_accel_limited_from_rest():
    bus, arm, ad, clock = make()
    ad.on_setpoint(sp(START), clock())
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.tick(clock())
    before = last_cmd(bus)
    clock.sleep(PERIOD)
    step = np.array(START) + 1.0
    ad.on_setpoint(sp(step, seq=2), clock())
    ad.tick(clock())
    velocity = np.abs(last_cmd(bus) - before) / PERIOD
    assert np.all(velocity <= AMAX * PERIOD + 1e-9)
    assert np.all(velocity > 0.0)


def test_tracking_reaches_the_target_and_stops_there():
    bus, arm, ad, clock = make()
    ad.on_setpoint(sp(START), clock())
    target = np.array([0.5, 0.6, 0.7, -0.4, 0.3, 0.2])
    cycles(ad, clock, 3.0, setpoint=target)
    assert last_cmd(bus) == pytest.approx(target, abs=1e-6)
    assert arm.q == pytest.approx(target, abs=1e-6)


def test_velocity_reported_null():
    bus, arm, ad, clock = make()
    js, status, _ = ad.tick(clock())
    state = js.chains[CHAIN]
    assert state.velocity is None
    assert state.names == NAMES
    assert state.position == pytest.approx(START)
    assert status.mode == "setpoint" and status.enabled is True and status.fault is None


# ---------------------------------------------------------------- start, limits, first setpoint

def test_hold_below_lower_limit_is_not_a_fault():
    # the arm rests on its hard stops: joints 2 and 3 read -0.022, below the description's lower limit 0
    start = (0.0, -0.022, -0.022, 0.0, 0.0, 0.0)
    bus, arm, ad, clock = make(start=start)
    for _ in range(10):
        js, status, _ = ad.tick(clock())
        clock.sleep(PERIOD)
        assert status.fault is None and status.estop is None
        assert last_cmd(bus) == pytest.approx(start)
        assert all(c[3] > 0.0 for c in bus.commands[-6:])


def test_first_setpoint_far_from_measured_is_followed_at_the_description_speed():
    # contract item 3: the arm moves toward the latest valid setpoint, the first one too (L1 A4 streams a step as
    # its first setpoint). The tracker keeps it within the description's velocity and acceleration.
    bus, arm, ad, clock = make(start=(0.5, 0.2, 0.3, 0.0, 0.0, 0.0))
    ad.tick(clock())
    clock.sleep(PERIOD)
    target = [0.0, 0.2, 0.3, 0.0, 0.0, 0.0]
    js, status, _ = cycles(ad, clock, 0.2, setpoint=target)
    assert status.fault is None and status.estop is None
    moved = 0.5 - last_cmd(bus)[0]
    assert 0.0 < moved <= 0.5 * AMAX[0] * (0.2 + PERIOD) ** 2  # from rest: a t^2 / 2 (+ one discrete step)
    js, status, _ = cycles(ad, clock, 2.0, setpoint=target)
    assert last_cmd(bus) == pytest.approx(target, abs=1e-6)


def test_first_setpoint_after_release_is_followed():
    # contract item 13 (L1 A6.release_explicit): after release the arm holds, then follows the next command
    # (L1 steps 0.1 rad from the measured position); it does not resume the command from before the estop
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    ad.on_estop("test", clock())
    cycles(ad, clock, 0.1)
    ad.on_release("r1", clock())
    step = [0.1, 0.3, 0.4, 0.1, 0.1, 0.1]
    js, status, _ = cycles(ad, clock, 1.0, setpoint=step)
    assert status.fault is None and status.estop is None
    assert last_cmd(bus) == pytest.approx(step, abs=1e-6)


def test_first_setpoint_outside_limits_is_refused_for_the_limits():
    bus, arm, ad, clock = make()
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.on_setpoint(sp([0.0, -0.5, 0.3, 0.0, 0.0, 0.0]), clock())
    js, status, _ = ad.tick(clock())
    assert status.fault == "setpoint_refused:limits" and status.estop is None
    assert last_cmd(bus) == pytest.approx(START)


def test_setpoint_outside_limits_refused_and_holds():
    # was: rejected and latched in ArmController; the contract refuses it without latching
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    ad.on_setpoint(sp([0.0, -0.5, 0.3, 0.0, 0.0, 0.0], seq=5), clock())
    js, status, _ = ad.tick(clock())
    assert status.fault == "setpoint_refused:limits" and status.estop is None
    assert last_cmd(bus) == pytest.approx(START)
    js, status, _ = cycles(ad, clock, 0.1, setpoint=START)  # the next valid setpoint clears it
    assert status.fault is None


def test_setpoint_with_wrong_joints_refused():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    bad = Setpoint(7, 0.5, {CHAIN: ChainTarget(NAMES[:5], START[:5])})
    ad.on_setpoint(bad, clock())
    js, status, _ = ad.tick(clock())
    assert status.fault == "setpoint_refused:names"
    assert last_cmd(bus) == pytest.approx(START)


def test_setpoint_just_below_limit_refused_by_core():
    # within limit_tolerance below a limit: the contract's core refuses it (the clip stays in drive("track"))
    bus, arm, ad, clock = make(start=(0.0, 0.0, 0.0, 0.0, 0.0, 0.0))
    ad.on_setpoint(sp([0.0, -0.01, 0.0, 0.0, 0.0, 0.0]), clock())
    js, status, _ = ad.tick(clock())
    assert status.fault == "setpoint_refused:limits"


def test_expired_setpoint_holds_measured():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    target = [0.4, 0.2, 0.3, 0.0, 0.0, 0.0]
    ad.on_setpoint(sp(target, seq=3, expires_in=0.1), clock())
    cycles(ad, clock, 0.06)
    moving = last_cmd(bus)[0]
    cycles(ad, clock, 0.3)  # the setpoint expired: hold where the arm was measured
    assert 0.0 < moving < 0.4
    assert last_cmd(bus)[0] < 0.4 - 1e-3
    held = last_cmd(bus).copy()
    cycles(ad, clock, 0.2)
    assert last_cmd(bus) == pytest.approx(held)


# ---------------------------------------------------------------- stop, estop, release

def test_stop_holds_and_confirms():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    target = [0.5, 0.2, 0.3, 0.0, 0.0, 0.0]
    cycles(ad, clock, 0.4, setpoint=target)
    at_stop = arm.q.copy()  # measured at the last cycle before the stop
    ad.on_stop("s1", clock())
    js, status, _ = ad.tick(clock())
    assert (status.stop.id, status.stop.state) == ("s1", "issued")
    js, status, _ = cycles(ad, clock, 0.4)
    assert (status.stop.id, status.stop.state) == ("s1", "confirmed")
    assert last_cmd(bus) == pytest.approx(at_stop)


def test_estop_holds_in_place_and_release_holds():
    # B1: a contract estop latches and holds where the arm is (kp as normal), it does not damp
    bus, arm, ad, clock = make(gravity=lambda q: np.full(6, 1.0))
    cycles(ad, clock, 0.1, setpoint=START)
    target = [0.6, 0.5, 0.6, 0.2, 0.2, 0.2]
    cycles(ad, clock, 0.4, setpoint=target)
    ad.on_estop("test", clock())
    at_estop = arm.q.copy()
    js, status, _ = ad.tick(clock())
    assert (status.estop.reason, status.estop.state) == ("test", "issued")
    assert last_cmd(bus) == pytest.approx(at_estop)
    assert all(c[3] > 0.0 for c in bus.commands[-6:])  # kp as normal
    assert all(c[5] != 0.0 for c in bus.commands[-6:])  # gravity feedforward kept
    for i in range(15):  # setpoints during the estop change nothing
        clock.sleep(PERIOD)
        ad.on_setpoint(sp(target, seq=100 + i), clock())
        js, status, _ = ad.tick(clock())
        assert last_cmd(bus) == pytest.approx(at_estop)
    assert status.estop.state == "confirmed"  # the fake arm held still for more than 0.2 s
    clock.sleep(PERIOD)
    ad.on_release("r1", clock())
    js, status, _ = ad.tick(clock())
    assert (status.release.id, status.release.state) == ("r1", "done")
    assert status.estop is None and status.fault is None
    assert last_cmd(bus) == pytest.approx(arm.q)
    assert last_cmd(bus) == pytest.approx(at_estop)  # not the target from before the estop
    cycles(ad, clock, 0.2)
    assert last_cmd(bus) == pytest.approx(at_estop)


# ---------------------------------------------------------------- hardware faults

def test_link_lost_latches_and_damps():
    bus, arm, ad, clock = make(gravity=lambda q: np.full(6, 1.0))
    cycles(ad, clock, 0.1, setpoint=START)
    bus.freeze("joint4")
    statuses = []
    for _ in range(HW.stale_feedback_ticks):
        js, status, _ = ad.tick(clock())
        statuses.append(status)
        clock.sleep(PERIOD)
    assert statuses[-2].fault is None  # 4 stale cycles: not yet
    status = statuses[-1]
    assert status.fault == "link_lost"
    assert status.estop is not None and status.estop.reason == "link_lost"
    assert all(c[3] == 0.0 and c[4] > 0.0 and c[5] == 0.0 for c in bus.commands[-6:])  # damped, no feedforward
    ad.on_setpoint(sp(START, seq=50), clock())  # dropped while latched
    js, status, _ = ad.tick(clock())
    assert status.fault == "link_lost"
    assert all(c[3] == 0.0 for c in bus.commands[-6:])


def test_missing_motor_is_link_lost_at_once():
    bus, arm, ad, clock = make()
    ad.tick(clock())
    clock.sleep(PERIOD)
    bus.silent.add("joint2")
    js, status, _ = ad.tick(clock())
    assert status.fault == "link_lost"
    assert all(c[3] == 0.0 for c in bus.commands[-6:])


def test_release_while_link_down_relatches():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    bus.freeze("joint4")
    cycles(ad, clock, PERIOD * (HW.stale_feedback_ticks + 1))
    n = len(bus.commands)
    ad.on_release("r1", clock())
    js, status, _ = ad.tick(clock())
    assert (status.release.id, status.release.state) == ("r1", "done")
    assert status.fault == "link_lost" and status.estop.reason == "link_lost"
    assert all(c[3] == 0.0 for c in bus.commands[n:])  # never a hold frame in between


@pytest.mark.parametrize("fault", ["link_lost", "over_temperature:joint3"])
def test_release_while_fault_present_is_atomic(fault):
    # a release with the hardware fault still there latches again at once, inside on_release: no status with the
    # estop cleared and the release done is ever there to be published (the node sends status after each event)
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    if fault == "link_lost":
        bus.freeze("joint4")
    else:
        bus.temps["joint3"] = 71.0
    js, status, _ = cycles(ad, clock, PERIOD * (HW.stale_feedback_ticks + 1))
    assert status.estop is not None and status.fault == fault
    n = len(bus.commands)
    ad.on_release("r1", clock())
    status = ad.status(clock())  # what the node would send right after the release event, before any tick
    assert (status.release.id, status.release.state) == ("r1", "done")
    assert status.estop is not None and status.estop.reason == fault and status.fault == fault
    js, status, _ = ad.tick(clock())
    assert status.estop is not None and status.fault == fault
    assert all(c[3] == 0.0 for c in bus.commands[n:])  # still damped, never a hold frame
    # the fault cleared: the next release really releases and the arm holds where it is
    bus.frozen.clear()
    bus.temps["joint3"] = 40.0
    clock.sleep(PERIOD)
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.on_release("r2", clock())
    status = ad.status(clock())
    assert status.estop is None and status.fault is None and status.release.id == "r2"
    ad.tick(clock())
    assert bus.last_kp("joint1") > 0.0


def test_hard_stop_start_first_setpoint_at_limit_is_followed():
    # the real arm rests on its hard stops (joints 2 and 3 read -0.022, lower limit 0); the executor clamps its
    # start into the limits, so its first setpoint has 0.0 there: inside the limits -> followed
    start = (0.0, -0.022, -0.022, 0.0, 0.0, 0.0)
    bus, arm, ad, clock = make(start=start)
    ad.tick(clock())
    clock.sleep(PERIOD)
    first = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
    js, status, _ = cycles(ad, clock, 0.5, setpoint=first)
    assert status.fault is None and status.estop is None
    assert last_cmd(bus)[1:3] == pytest.approx([0.0, 0.0], abs=1e-6)
    assert all(c[3] > 0.0 for c in bus.commands[-6:])


def test_over_temperature_fault():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    bus.temps["joint3"] = 71.0
    js, status, _ = ad.tick(clock())
    assert status.fault == "over_temperature:joint3"
    assert status.estop.reason == "over_temperature:joint3"
    assert all(c[3] == 0.0 for c in bus.commands[-6:])
    # cooled down, moved by hand while damped: release holds where the arm is now, with kp again
    bus.temps["joint3"] = 40.0
    bus.move_by_hand("joint1", 0.25)
    clock.sleep(PERIOD)
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.on_release("r2", clock())
    js, status, _ = ad.tick(clock())
    assert status.fault is None and status.estop is None
    assert last_cmd(bus)[0] == pytest.approx(0.25)
    assert bus.last_kp("joint1") > 0.0


def test_tracking_error_latches_and_damps():
    bus, arm, ad, clock = make(stuck=("joint2",))
    cycles(ad, clock, 0.1, setpoint=START)
    status = None
    for i in range(200):
        ad.on_setpoint(sp([0.0, 1.2, 0.3, 0.0, 0.0, 0.0], seq=10 + i), clock())
        js, status, _ = ad.tick(clock())
        clock.sleep(PERIOD)
        if status.estop is not None:
            break
    assert status.fault == "tracking_error:joint2" and status.estop.reason == "tracking_error:joint2"
    assert all(c[3] == 0.0 for c in bus.commands[-6:])


def test_hardware_fault_during_contract_estop_damps():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    ad.on_estop("operator", clock())
    ad.tick(clock())
    assert bus.last_kp("joint1") > 0.0  # B1 hold
    clock.sleep(PERIOD)
    bus.temps["joint5"] = 80.0
    js, status, _ = ad.tick(clock())
    assert status.fault == "over_temperature:joint5"
    assert status.estop.reason == "operator"  # the first reason stays
    assert all(c[3] == 0.0 for c in bus.commands[-6:])


# ---------------------------------------------------------------- read only

from test_motorbridge_bus import MOVES, FakeCounter, stub  # noqa: E402,F401  (stub is a fixture)


def test_read_only_never_moves(stub):
    log, _ = stub
    bus, arm, ad, clock = make(enabled=False, bus=MotorBridgeBus(HW, counter=FakeCounter()))
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.on_setpoint(sp([0.1 * m.can_id for m in HW.motors]), clock())
    ad.tick(clock())
    ad.on_setpoint(sp([0.1 * m.can_id + 0.3 for m in HW.motors], seq=2), clock())
    for _ in range(5):
        clock.sleep(PERIOD)
        js, status, _ = ad.tick(clock())
    ad.on_stop("s1", clock())
    ad.on_estop("x", clock())
    ad.on_release("r1", clock())
    ad.on_upstream_lost("joint_setpoint", clock())
    for _ in range(5):
        clock.sleep(PERIOD)
        js, status, _ = ad.tick(clock())
    arm.close()
    assert not {e[0] for e in log} & MOVES
    assert status.enabled is False
    assert js.chains[CHAIN].position == pytest.approx([0.1 * m.can_id for m in HW.motors])


def test_read_only_fake_bus_sends_nothing():
    bus, arm, ad, clock = make(enabled=False)
    cycles(ad, clock, 0.2, setpoint=START)
    ad.on_estop("x", clock())
    cycles(ad, clock, 0.1)
    arm.close()
    assert bus.commands == [] and bus.enable_calls == 0



# ---------------------------------------------------------------- exit

def test_exit_may_lower_only_with_nothing_latched():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    assert ad.exit_may_lower()
    ad.on_estop("op", clock())
    ad.tick(clock())
    assert not ad.exit_may_lower()  # the operator stopped the arm: it may be blocked
    clock.sleep(PERIOD)
    ad.on_release("r1", clock())
    ad.tick(clock())
    assert ad.exit_may_lower()


def test_exit_may_not_lower_after_a_hardware_fault():
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    bus.freeze("joint4")
    for _ in range(HW.stale_feedback_ticks + 1):
        ad.tick(clock())
        clock.sleep(PERIOD)
    assert not ad.exit_may_lower()


def test_exit_may_not_lower_right_after_a_hardware_fault_release():
    # review I2: released, but no tick yet: the arm is still damped and its command stale
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    bus.temps["joint3"] = 90.0
    ad.tick(clock())
    clock.sleep(PERIOD)
    bus.temps["joint3"] = 30.0
    ad.tick(clock())  # damped, the fault gone
    clock.sleep(PERIOD)
    ad.on_release("r1", clock())
    assert not ad.core.latched
    assert not ad.exit_may_lower()  # arm.mode is still "damp"
    ad.tick(clock())
    assert ad.exit_may_lower()  # holding again


def test_exit_may_not_lower_with_a_read_fault_not_yet_latched(monkeypatch):
    bus, arm, ad, clock = make()
    cycles(ad, clock, 0.1, setpoint=START)
    bus.temps["joint3"] = 90.0
    monkeypatch.setattr(ad.core, "on_fault", lambda *a, **k: (_ for _ in ()).throw(RuntimeError("core broke")))
    with pytest.raises(RuntimeError):
        ad.tick(clock())
    assert not ad.core.latched
    assert not ad.exit_may_lower()


class SaggingBus(FakeBus):
    """A real arm holding under kp: it settles `sag` below each joint's command (gravity model error)."""

    def __init__(self, hw, start_joints, sag=0.003):
        super().__init__(hw, start_joints)
        self.sag = sag

    def poll(self):
        self._tick += 1
        if not self.enabled:
            return
        for joint, (pos, _vel, kp, _kd, _tau) in self._last.items():
            if kp > 0:
                self.pos[joint] = pos - self.sag


def test_release_keeps_the_hold_command_so_the_arm_does_not_move():
    # P7 A6 (2026-12-03): after the release the arm crept 0.0023 rad (limit 0.002) before any new command: the hold
    # target stepped from the estop's command to the measured position, which sits one holding error below it
    bus = SaggingBus(HW, START)
    _, arm, ad, clock = make(bus=bus)
    cycles(ad, clock, 0.2, setpoint=[0.3, 0.4, 0.5, 0.1, 0.1, 0.1])
    ad.on_estop("op", clock())
    cycles(ad, clock, 0.5)
    held = np.array([bus.motor_pos(j) for j in HW.joints])
    ad.on_release("r1", clock())
    cycles(ad, clock, 0.5)
    assert np.array([bus.motor_pos(j) for j in HW.joints]) == pytest.approx(held, abs=1e-9)
    assert ad.status(clock()).estop is None
    cycles(ad, clock, 0.3, setpoint=[0.35, 0.45, 0.55, 0.15, 0.15, 0.15])  # a new command moves it as usual
    assert bus.motor_pos("joint1") > held[0] + 0.01


def test_keep_does_not_survive_a_hardware_fault():
    # review of 1586e60, I1: a fault in the first tick after the release damped the arm with the keep still set; the
    # fault's release then sent the pre-fault command and drove the sunk arm back up
    bus = SaggingBus(HW, START)
    _, arm, ad, clock = make(bus=bus)
    cycles(ad, clock, 0.2, setpoint=[0.3, 0.4, 0.5, 0.1, 0.1, 0.1])
    ad.on_estop("op", clock())
    cycles(ad, clock, 0.5)
    ad.on_release("r1", clock())
    bus.temps["joint3"] = 71.0  # the very next read reports the fault
    js, status, _ = cycles(ad, clock, 0.2)
    assert status.fault == "over_temperature:joint3"
    for j in HW.joints:  # damped, the arm sinks
        bus.pos[j] -= 0.02
    bus.temps["joint3"] = 40.0
    cycles(ad, clock, 0.1)
    sunk = arm.q.copy()
    ad.on_release("r2", clock())
    cycles(ad, clock, 0.1)
    assert ad.status(clock()).estop is None
    assert last_cmd(bus) == pytest.approx(sunk, abs=1e-9)  # holds where it sank, not the command from before


def test_stop_ends_the_keep():
    # review of 1586e60, M2: a stop holds where the arm is, whether or not the reading repeats bit for bit
    bus = SaggingBus(HW, START)
    _, arm, ad, clock = make(bus=bus)
    cycles(ad, clock, 0.2, setpoint=[0.3, 0.4, 0.5, 0.1, 0.1, 0.1])
    ad.on_estop("op", clock())
    cycles(ad, clock, 0.5)
    ad.on_release("r1", clock())
    cycles(ad, clock, 0.1)
    reading = arm.q.copy()
    ad.on_stop("s1", clock())
    ad.tick(clock())
    assert last_cmd(bus) == pytest.approx(reading, abs=1e-9)


@pytest.mark.parametrize("event", ["estop", "upstream_lost"])
def test_estop_and_upstream_lost_end_the_keep(event):
    bus = SaggingBus(HW, START)
    _, arm, ad, clock = make(bus=bus)
    cycles(ad, clock, 0.2, setpoint=[0.3, 0.4, 0.5, 0.1, 0.1, 0.1])
    ad.on_estop("op", clock())
    cycles(ad, clock, 0.5)
    ad.on_release("r1", clock())
    cycles(ad, clock, 0.1)
    if event == "estop":
        ad.on_estop("op2", clock())
    else:
        ad.on_upstream_lost("setpoint", clock())
    assert ad._keep is None


def test_a_second_release_with_nothing_latched_keeps_the_keep():
    # review of e232778, I2: a release with nothing latched changes nothing (core), so it must not end the keep
    bus = SaggingBus(HW, START)
    _, arm, ad, clock = make(bus=bus)
    cycles(ad, clock, 0.2, setpoint=[0.3, 0.4, 0.5, 0.1, 0.1, 0.1])
    ad.on_estop("op", clock())
    cycles(ad, clock, 0.5)
    held = np.array([bus.motor_pos(j) for j in HW.joints])
    ad.on_release("r1", clock())
    cycles(ad, clock, 0.2)
    ad.on_release("r2", clock())
    cycles(ad, clock, 0.3)
    assert np.array([bus.motor_pos(j) for j in HW.joints]) == pytest.approx(held, abs=1e-9)


# ---------------------------------------------------------------- gripper (motor 7): contract 1.1 end effector

import json  # noqa: E402

from b601_rs_node.bus import GRIPPER  # noqa: E402
from b601_rs_node.gripper import GripperMotor  # noqa: E402
from dora_moveit.controller.messages import DEFAULTS  # noqa: E402

G = HW.gripper
KP_DEFAULT = G.kp_min + (G.kp_max - G.kp_min) * G.default_effort  # effort null (the config's default_effort)


def make_gripper(opening=1.0, obj=None, enabled=True, start=START, **bus_kw):
    """The adapter on the fake arm with the fake gripper on motor 7 at ``opening`` (``obj``: an object a closing
    gripper stops at), started as the node starts it (``arm.start``, then ``start_gripper``)."""
    clock = FakeClock()
    bus = FakeBus(HW, start_joints=start, gripper_start=opening, gripper_object=obj, **bus_kw)
    grip = GripperMotor(bus, G, HW.max_temperature_c, HW.stale_feedback_ticks, HW.tracking_breach_ticks,
                        period=PERIOD)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep, gripper=grip)
    arm.start(enable=enabled)
    adapter = B601Adapter(arm, make_core(DESC), CHAIN, enabled, wall=clock)
    adapter.start_gripper()
    return bus, arm, adapter, clock


def ee(position, id="c1", effort=None):
    """An ``end_effector`` command as it arrives (UTF-8 JSON bytes)."""
    return json.dumps({"id": id, "position": position, "effort": effort}).encode()


def until_done(ad, clock, max_s=DEFAULTS.ee_timeout_s):
    """Tick every control period until the gripper's command is no longer ``moving`` (at most ``max_s``). Returns
    the last status and the time it took."""
    t0 = clock()
    status = ad.status(clock())
    while clock() - t0 < max_s:
        _, status, _ = ad.tick(clock())
        clock.sleep(PERIOD)
        if status.end_effector.state != "moving":
            break
    return status, clock() - t0


def gripper_frames(bus, n=0):
    """The gripper's MIT frames sent since ``bus.commands[n]``."""
    return [c for c in bus.commands[n:] if c[0] == GRIPPER]


def joint_frames(bus, n=0):
    return [c for c in bus.commands[n:] if c[0] != GRIPPER]


def opening_of(frame):
    """The opening a frame (joint, pos, vel, kp, kd, tau) commands."""
    return G.to_opening(frame[1])


def test_close_reaches():
    bus, arm, ad, clock = make_gripper(opening=1.0)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.0), clock())
    e = ad.status(clock()).end_effector
    assert (e.state, e.target, e.id, e.fault) == ("moving", 0.0, "c1", None)
    status, took = until_done(ad, clock)
    e = status.end_effector
    assert (e.state, e.target, e.id, e.fault) == ("reached", 0.0, "c1", None)
    assert took < DEFAULTS.ee_timeout_s
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(0.0, abs=0.03)  # the L1 truth bound at reached
    assert status.estop is None and status.fault is None
    cycles(ad, clock, 0.2)
    assert arm.gripper.mode == "hold" and arm.gripper.cmd == 0.0  # reached: held at the target


def test_close_on_object_ends_blocked_and_squeezes():
    # after blocked the gripper holds a small squeeze past the contact, not the full target (rule 3 of
    # the README's "The gripper": the stall current stays low)
    bus, arm, ad, clock = make_gripper(opening=1.0, obj=0.4)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.0), clock())
    status, _ = until_done(ad, clock)
    e = status.end_effector
    assert (e.state, e.target, e.fault) == ("blocked", 0.0, None)
    assert e.position == pytest.approx(0.4, abs=1e-6)
    n = len(bus.commands)
    js, status, _ = cycles(ad, clock, 1.0)
    assert status.end_effector.state == "blocked" and status.estop is None and status.fault is None
    assert arm.gripper.mode == "hold"
    assert arm.gripper.cmd == pytest.approx(0.4 - G.squeeze, abs=1e-6)  # 0.35
    frames = gripper_frames(bus, n)
    assert len(frames) == 50 and all(opening_of(f) == pytest.approx(0.35, abs=1e-6) for f in frames)
    assert all(f[3] == pytest.approx(KP_DEFAULT) for f in frames) and G.kp_min < KP_DEFAULT < G.kp_max


def test_squeeze_never_passes_the_target():
    # a close to 0.3 blocked at 0.33: the squeeze (0.05) would hold 0.28; it stops at the command's target
    bus, arm, ad, clock = make_gripper(opening=1.0, obj=0.33)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.3), clock())
    status, _ = until_done(ad, clock)
    assert (status.end_effector.state, status.end_effector.target) == ("blocked", 0.3)
    cycles(ad, clock, 0.2)
    assert arm.gripper.cmd == pytest.approx(0.30, abs=1e-9)
    assert opening_of(gripper_frames(bus)[-1]) == pytest.approx(0.30, abs=1e-9)


def test_open_after_blocked_lets_go():
    # letting go of an object: an open right after a close ended blocked leaves the squeeze; the ramp starts from
    # the measured opening (the contact), not from the squeezed command
    bus, arm, ad, clock = make_gripper(opening=1.0, obj=0.4)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.0), clock())
    until_done(ad, clock)
    cycles(ad, clock, 0.2)
    assert arm.gripper.cmd == pytest.approx(0.35, abs=1e-6)
    n = len(bus.commands)
    ad.on_end_effector(ee(1.0, id="o1"), clock())
    ad.tick(clock())
    clock.sleep(PERIOD)
    first = gripper_frames(bus, n)[0]
    assert 0.4 - 1e-9 <= opening_of(first) <= 0.4 + G.max_speed * PERIOD + 1e-9
    status, _ = until_done(ad, clock)
    e = status.end_effector
    assert (e.state, e.target, e.id, e.fault) == ("reached", 1.0, "o1", None)
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(1.0, abs=0.03)
    opened = [opening_of(f) for f in gripper_frames(bus, n)]
    assert all(b >= a - 1e-9 for a, b in zip(opened, opened[1:]))  # opens all the way, never squeezes again
    assert min(opened) >= 0.4 - 1e-9


@pytest.mark.parametrize("value, reason", [
    (json.dumps({"id": "c1", "position": 1.5, "effort": None}).encode(), "out_of_range"),
    (json.dumps({"id": "c1", "position": float("nan"), "effort": None}).encode(), "not_finite"),
    (json.dumps({"id": "c1", "position": 0.0}).encode(), "format"),  # the effort key is required
    (b"not json", "format"),
])
def test_refused_commands(value, reason):
    bus, arm, ad, clock = make_gripper(opening=0.6)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(value, clock())
    status = ad.status(clock())
    e = status.end_effector
    assert (e.state, e.target, e.fault) == ("failed", None, "end_effector_refused:" + reason)
    assert status.estop is None and status.fault is None  # the arm is not concerned
    js, status, _ = cycles(ad, clock, 0.5)
    assert status.end_effector.state == "failed"
    assert status.end_effector.position == pytest.approx(0.6)
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(0.6)  # the opening unchanged
    assert opening_of(gripper_frames(bus)[-1]) == pytest.approx(0.6)


def closing_then(event):
    """Close from fully open; after 0.3 s (still moving) send ``event`` (``"estop"``, ``"stop"`` or ``"refusal"``: a
    malformed command); returns the fixture and the status right after the event."""
    bus, arm, ad, clock = make_gripper(opening=1.0)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.0), clock())
    cycles(ad, clock, 0.3)
    assert ad.status(clock()).end_effector.state == "moving"
    assert 0.6 < arm.gripper.opening < 0.8
    if event == "estop":
        ad.on_estop("op", clock())
    elif event == "stop":
        ad.on_stop("s1", clock())
    else:
        ad.on_end_effector(b"not json", clock())
    return bus, arm, ad, clock, ad.status(clock())


def assert_holds_where_measured(bus, arm, ad, clock, seconds=0.6):
    """Every cycle the gripper holds (kp > 0) at the opening measured, never above it (never opens), and it no
    longer closes: the opening after the first cycle stays."""
    held = None
    for _ in range(int(round(seconds / PERIOD))):
        ad.tick(clock())
        clock.sleep(PERIOD)
        measured = arm.gripper.opening
        held = measured if held is None else held
        frame = bus.last_gripper_frame()  # (pos, vel, kp, kd, tau)
        assert arm.gripper.mode == "hold"
        assert arm.gripper.cmd == pytest.approx(measured, abs=1e-9)
        assert G.to_opening(frame[0]) <= measured + 1e-9
        assert frame[2] > 0.0
        assert measured == pytest.approx(held, abs=1e-9)
    return held


def test_stop_while_closing_hold_does_not_follow_a_push():
    # the hold after a stop is fixed where the gripper was measured then: pushed wider from outside (a hand the
    # fake motor cannot overcome), the command stays, it never opens toward the push
    bus, arm, ad, clock, status = closing_then("stop")
    held = assert_holds_where_measured(bus, arm, ad, clock, seconds=0.1)
    bus.stuck.add(GRIPPER)
    bus.move_gripper_by_hand(held + 0.15)
    for _ in range(25):
        ad.tick(clock())
        clock.sleep(PERIOD)
        assert arm.gripper.opening == pytest.approx(held + 0.15)  # measured where pushed
        assert arm.gripper.mode == "hold" and arm.gripper.cmd == held
        assert opening_of(gripper_frames(bus)[-1]) == pytest.approx(held, abs=1e-9)
    assert ad.status(clock()).estop is None  # within max_tracking_error: no fault


def test_a_second_stop_fixes_a_new_hold():
    # the same command id stopped twice: the second stop holds where the gripper is then, not the first stop's hold
    # (that would open it back)
    bus, arm, ad, clock, status = closing_then("stop")
    first = assert_holds_where_measured(bus, arm, ad, clock, seconds=0.1)
    ad.on_end_effector(ee(0.0), clock())  # "c1" again
    cycles(ad, clock, 0.2)
    ad.on_stop("s2", clock())
    second = assert_holds_where_measured(bus, arm, ad, clock, seconds=0.2)
    assert second < first - 0.1


def test_idle_hold_does_not_follow_a_push():
    # idle from start: held at the opening measured at start, whatever the gripper is pushed to
    bus, arm, ad, clock = make_gripper(opening=0.6)
    cycles(ad, clock, 0.1)
    bus.stuck.add(GRIPPER)
    bus.move_gripper_by_hand(0.75)
    for _ in range(25):
        ad.tick(clock())
        clock.sleep(PERIOD)
        assert arm.gripper.opening == pytest.approx(0.75)
        assert arm.gripper.mode == "hold" and arm.gripper.cmd == pytest.approx(0.6, abs=1e-12)
        assert opening_of(gripper_frames(bus)[-1]) == pytest.approx(0.6, abs=1e-9)
    assert ad.status(clock()).end_effector.state == "idle"


@pytest.mark.parametrize("opening", [1.10, -0.05])
def test_a_reading_outside_0_1_is_held_where_it_is_while_idle_and_through_the_exit(opening):
    # the jaws read past a calibrated end at start (1.10: wider than open_pos; -0.05: past closed_pos): idle, the
    # node holds the reading itself (not the reading clipped to [0, 1]) from enable through the exit, so motor 7
    # never moves on its own; arm_status reports the opening clipped
    bus, arm, ad, clock = make_gripper(opening=opening)
    at = bus.gripper_motor_pos()
    js, status, _ = cycles(ad, clock, 0.5)
    e = status.end_effector
    assert (e.state, e.position) == ("idle", min(max(opening, 0.0), 1.0))
    assert status.estop is None and status.fault is None
    assert arm.close(lower=ad.exit_may_lower()) == "disabled"
    frames = gripper_frames(bus)
    assert len(frames) > 25 and all(f[1] == pytest.approx(at, abs=1e-12) and f[3] > 0.0 for f in frames)
    assert bus.gripper_motor_pos() == pytest.approx(at, abs=1e-12) and bus.disable_calls == 1


@pytest.mark.parametrize("opening", [1.10, -0.05])
def test_release_of_a_gripper_fault_holds_a_reading_outside_0_1_where_it_is(opening):
    # pushed past a calibrated end while damped after a gripper fault: after the release the gripper holds the
    # reading itself (failed), not the reading clipped to [0, 1], so the release does not move it
    bus, arm, ad, clock = make_gripper(opening=0.5)
    cycles(ad, clock, 0.1, setpoint=START)
    bus.temps[GRIPPER] = 71.0
    js, status, _ = cycles(ad, clock, 0.1)
    assert status.estop.reason == "over_temperature:gripper" and arm.gripper.mode == "damp"
    bus.temps[GRIPPER] = 40.0
    bus.move_gripper_by_hand(opening)
    at = bus.gripper_motor_pos()
    cycles(ad, clock, 0.1)
    ad.on_release("r1", clock())
    js, status, _ = cycles(ad, clock, 0.5)
    e = status.end_effector
    assert status.estop is None and (e.state, e.position) == ("failed", min(max(opening, 0.0), 1.0))
    pos, _vel, kp, _kd, _tau = bus.last_gripper_frame()
    assert arm.gripper.mode == "hold" and kp > 0.0 and pos == pytest.approx(at, abs=1e-12)
    assert bus.gripper_motor_pos() == pytest.approx(at, abs=1e-12) and arm.gripper_fault is None


def test_estop_while_closing_holds():
    bus, arm, ad, clock, status = closing_then("estop")
    e = status.end_effector
    assert (e.state, e.fault, e.target) == ("failed", "estop", None)
    assert_holds_where_measured(bus, arm, ad, clock)
    assert ad.status(clock()).end_effector.state == "failed"


def test_stop_while_closing_holds():
    bus, arm, ad, clock, status = closing_then("stop")
    e = status.end_effector
    assert (e.state, e.fault, e.target) == ("failed", "stopped", None)
    assert_holds_where_measured(bus, arm, ad, clock)


def test_upstream_lost_while_closing_holds():
    bus, arm, ad, clock = make_gripper(opening=1.0)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.0), clock())
    cycles(ad, clock, 0.3)
    ad.on_upstream_lost("joint_setpoint", clock())
    e = ad.status(clock()).end_effector
    assert (e.state, e.fault) == ("failed", "stopped")
    assert_holds_where_measured(bus, arm, ad, clock)


def test_refusal_while_closing_holds_where_measured():
    # a refused command ends a running move (GripperCore): like a stop, the gripper holds where it is measured then
    bus, arm, ad, clock, status = closing_then("refusal")
    e = status.end_effector
    assert (e.state, e.fault, e.target) == ("failed", "end_effector_refused:format", None)
    assert_holds_where_measured(bus, arm, ad, clock)


# a refusal while the gripper is not moving keeps the hold it had (the squeeze, the target, the earlier fixed hold):
# GripperCore reports it failed, the motor does not let go of what it holds

def blocked_on_object(**bus_kw):
    """Closed (effort null) on an object at 0.4: blocked, squeezing at 0.35."""
    bus, arm, ad, clock = make_gripper(opening=1.0, obj=0.4, **bus_kw)
    cycles(ad, clock, 0.1, setpoint=START)
    ad.on_end_effector(ee(0.0), clock())
    status, _ = until_done(ad, clock)
    assert status.end_effector.state == "blocked"
    cycles(ad, clock, 0.1)
    assert arm.gripper.cmd == pytest.approx(0.35, abs=1e-6)
    return bus, arm, ad, clock


def assert_hold_kept(bus, arm, ad, clock, opening, kp=KP_DEFAULT, seconds=0.5):
    """For ``seconds`` of cycles the gripper holds ``opening`` with ``kp``."""
    for _ in range(int(round(seconds / PERIOD))):
        ad.tick(clock())
        clock.sleep(PERIOD)
        frame = bus.last_gripper_frame()  # (pos, vel, kp, kd, tau)
        assert arm.gripper.mode == "hold" and arm.gripper.cmd == pytest.approx(opening, abs=1e-6)
        assert G.to_opening(frame[0]) == pytest.approx(opening, abs=1e-6) and frame[2] == pytest.approx(kp)


def test_refusal_while_blocked_keeps_the_squeeze():
    bus, arm, ad, clock = blocked_on_object()
    ad.on_end_effector(b"not json", clock())
    e = ad.status(clock()).end_effector
    assert (e.state, e.fault) == ("failed", "end_effector_refused:format")  # GripperCore's status, as it is
    assert_hold_kept(bus, arm, ad, clock, 0.35)
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(0.4)


def test_estop_while_blocked_then_a_refused_command_keeps_the_squeeze():
    bus, arm, ad, clock = blocked_on_object()
    ad.on_estop("op", clock())
    assert ad.status(clock()).end_effector.state == "blocked"  # an estop ends only a moving command
    assert_hold_kept(bus, arm, ad, clock, 0.35, seconds=0.1)
    ad.on_end_effector(ee(0.0, id="c2"), clock())
    e = ad.status(clock()).end_effector
    assert (e.state, e.id, e.fault) == ("failed", "c2", "end_effector_refused:estop_latched")
    assert_hold_kept(bus, arm, ad, clock, 0.35)


def test_arm_fault_while_blocked_keeps_the_squeeze():
    # a fault of joints 1-6 with an object held (rule 1 of the README's "The gripper"): the arm damps, the gripper
    # keeps squeezing, and a command sent during the fault (refused: estop_latched) does not let go either
    bus, arm, ad, clock = blocked_on_object(stuck=("joint3",))
    away = [0.0, 0.2, 1.3, 0.0, 0.0, 0.0]
    status = None
    for i in range(300):
        ad.on_setpoint(sp(away, seq=10 + i), clock())
        js, status, _ = ad.tick(clock())
        clock.sleep(PERIOD)
        assert arm.gripper.cmd == pytest.approx(0.35, abs=1e-6)
        if status.estop is not None:
            break
    assert status.fault == "tracking_error:joint3" and status.end_effector.state == "blocked"
    n = len(bus.commands)
    assert_hold_kept(bus, arm, ad, clock, 0.35, seconds=0.1)
    ad.on_end_effector(ee(1.0, id="c2"), clock())
    assert ad.status(clock()).end_effector.fault == "end_effector_refused:estop_latched"
    assert_hold_kept(bus, arm, ad, clock, 0.35)
    assert all(c[3] == 0.0 for c in joint_frames(bus, n))  # the arm damps throughout


def test_refusal_while_reached_keeps_the_target():
    bus, arm, ad, clock = make_gripper(opening=1.0)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.5, effort=1.0), clock())
    status, _ = until_done(ad, clock)
    assert status.end_effector.state == "reached"
    cycles(ad, clock, 0.1)
    bus.stuck.add(GRIPPER)
    bus.move_gripper_by_hand(0.6)  # pushed: measured 0.6, held at 0.5
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(1.5), clock())
    assert ad.status(clock()).end_effector.fault == "end_effector_refused:out_of_range"
    assert_hold_kept(bus, arm, ad, clock, 0.5, kp=G.kp_max)


def test_refusal_while_idle_keeps_the_hold():
    bus, arm, ad, clock = make_gripper(opening=0.6)
    cycles(ad, clock, 0.1)
    bus.stuck.add(GRIPPER)
    bus.move_gripper_by_hand(0.7)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(json.dumps({"id": "c1", "position": 0.0}).encode(), clock())  # no effort key
    assert ad.status(clock()).end_effector.fault == "end_effector_refused:format"
    assert_hold_kept(bus, arm, ad, clock, 0.6)


def test_command_while_latched_is_refused():
    bus, arm, ad, clock = make_gripper(opening=1.0)
    cycles(ad, clock, 0.1)
    ad.on_estop("op", clock())
    ad.tick(clock())
    clock.sleep(PERIOD)
    ad.on_end_effector(ee(0.0, id="c2"), clock())
    status = ad.status(clock())
    e = status.end_effector
    assert (e.state, e.id, e.target, e.fault) == ("failed", "c2", None, "end_effector_refused:estop_latched")
    assert status.estop is not None and status.estop.reason == "op"  # a gripper command never clears an estop
    cycles(ad, clock, 0.3)
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(1.0)


def test_arm_fault_while_closing_keeps_the_gripper_holding():
    # rule 1 of the README's "The gripper": a fault of joints 1-6 damps the arm; the gripper's command ends failed
    # (estop) and the gripper holds where it is (kp > 0), it does not open
    bus, arm, ad, clock = make_gripper(opening=1.0, stuck=("joint3",))
    cycles(ad, clock, 0.1, setpoint=START)
    away = [0.0, 0.2, 1.3, 0.0, 0.0, 0.0]
    status, closing = None, False
    for i in range(300):
        ad.on_setpoint(sp(away, seq=10 + i), clock())
        if not closing and abs(arm.cmd[2] - arm.q[2]) > HW.max_tracking_error:
            ad.on_end_effector(ee(0.0), clock())  # the breach count starts: the fault comes 0.5 s later
            closing = True
        js, status, _ = ad.tick(clock())
        clock.sleep(PERIOD)
        if status.estop is not None:
            break
    assert closing
    assert status.fault == "tracking_error:joint3" and status.estop.reason == "tracking_error:joint3"
    e = status.end_effector
    assert (e.state, e.fault, e.target) == ("failed", "estop", None)
    assert 0.2 < arm.gripper.opening < 0.8  # it was still closing
    n = len(bus.commands)
    held = assert_holds_where_measured(bus, arm, ad, clock)
    assert all(c[3] == 0.0 for c in joint_frames(bus, n))  # the arm damps
    assert G.to_opening(bus.gripper_motor_pos()) == pytest.approx(held)


def test_gripper_fault_latches_the_arm_and_damps_both():
    # rule 2 of the README's "The gripper", a fault of the gripper itself: the whole arm latches an estop with the
    # gripper's reason and damps; the gripper damps too
    bus, arm, ad, clock = make_gripper(opening=1.0)
    cycles(ad, clock, 0.1, setpoint=START)
    ad.on_end_effector(ee(0.0), clock())
    cycles(ad, clock, 0.2)
    n = len(bus.commands)
    bus.temps[GRIPPER] = 71.0
    js, status, _ = ad.tick(clock())
    clock.sleep(PERIOD)
    assert status.estop.reason == "over_temperature:gripper" and status.fault == "over_temperature:gripper"
    e = status.end_effector
    assert (e.state, e.fault, e.target) == ("failed", "over_temperature:gripper", None)
    assert arm.mode == "damp" and arm.gripper.mode == "damp"
    assert all(c[3] == 0.0 for c in bus.commands[n:])  # the joints and the gripper: kp 0 at once
    assert gripper_frames(bus, n)
    js, status, _ = cycles(ad, clock, 0.3)
    assert all(c[3] == 0.0 for c in bus.commands[n:])
    assert status.estop.reason == "over_temperature:gripper"
    assert not ad.exit_may_lower()


def test_release_with_the_gripper_fault_present_latches_again():
    # a release while the gripper fault is still read latches again at once (inside on_release, as for an arm
    # fault); the gripper keeps damping. Once the fault is gone a release releases, and the gripper
    # holds where it is measured then.
    bus, arm, ad, clock = make_gripper(opening=0.5)
    cycles(ad, clock, 0.1, setpoint=START)
    bus.temps[GRIPPER] = 71.0
    js, status, _ = cycles(ad, clock, 0.1)
    assert status.estop.reason == "over_temperature:gripper"
    n = len(bus.commands)
    ad.on_release("r1", clock())
    status = ad.status(clock())  # what the node sends right after the release event, before any tick
    assert (status.release.id, status.release.state) == ("r1", "done")
    assert status.estop is not None and status.estop.reason == "over_temperature:gripper"
    assert status.fault == "over_temperature:gripper"
    assert not ad.exit_may_lower()
    js, status, _ = cycles(ad, clock, 0.2)
    assert status.estop is not None
    assert all(c[3] == 0.0 for c in bus.commands[n:])  # still damping, never a hold frame in between
    assert arm.gripper.mode == "damp"
    # cooled down; what it held moved it while damped: the next release releases, the gripper holds there
    bus.temps[GRIPPER] = 40.0
    bus.move_gripper_by_hand(0.3)
    cycles(ad, clock, 0.1)
    assert arm.gripper.mode == "damp"  # no release yet
    ad.on_release("r2", clock())
    status = ad.status(clock())
    assert status.estop is None and status.fault is None and status.release.id == "r2"
    ad.tick(clock())
    assert arm.gripper.mode == "hold" and bus.last_gripper_frame()[2] > 0.0
    assert G.to_opening(bus.last_gripper_frame()[0]) == pytest.approx(0.3)
    assert ad.exit_may_lower()
    # the same fault again, the gripper moved while damped: the release holds it where it is then, not at 0.3
    clock.sleep(PERIOD)
    bus.temps[GRIPPER] = 71.0
    cycles(ad, clock, 0.1)
    assert arm.gripper.mode == "damp"
    bus.temps[GRIPPER] = 40.0
    bus.move_gripper_by_hand(0.2)
    cycles(ad, clock, 0.1)
    ad.on_release("r3", clock())
    ad.tick(clock())
    assert arm.gripper.mode == "hold" and arm.gripper.cmd == pytest.approx(0.2)


def test_exit_may_not_lower_with_a_gripper_fault_read_not_yet_latched(monkeypatch):
    bus, arm, ad, clock = make_gripper(opening=0.5)
    cycles(ad, clock, 0.1, setpoint=START)
    assert ad.exit_may_lower()
    bus.temps[GRIPPER] = 90.0
    monkeypatch.setattr(ad.core, "on_fault", lambda *a, **k: (_ for _ in ()).throw(RuntimeError("core broke")))
    with pytest.raises(RuntimeError):
        ad.tick(clock())
    assert not ad.core.latched
    assert not ad.exit_may_lower()


def test_status_has_end_effector_only_with_a_gripper():
    bus, arm, ad, clock = make()
    ad.start_gripper()  # no gripper: nothing
    assert ad.gripper is None
    ad.on_end_effector(ee(0.0), clock())  # ignored without a gripper
    js, status, _ = ad.tick(clock())
    assert status.end_effector is None
    bus, arm, ad, clock = make_gripper(opening=0.7)
    js, status, _ = ad.tick(clock())
    assert status.contract == "1.2"
    e = status.end_effector
    assert (e.kind, e.target, e.id, e.state, e.fault) == ("gripper", None, None, "idle", None)
    assert e.position == pytest.approx(0.7)
    assert ad.status(clock()).end_effector == e


def test_read_only_gripper_reports_and_sends_nothing():
    bus, arm, ad, clock = make_gripper(opening=0.8, enabled=False)
    cycles(ad, clock, 0.1)
    ad.on_end_effector(ee(0.0), clock())
    js, status, _ = cycles(ad, clock, 0.5)
    assert status.enabled is False and status.estop is None and status.fault is None
    assert status.end_effector.state == "moving" and status.end_effector.position == pytest.approx(0.8)
    assert bus.commands == [] and arm.gripper.mode == "none"


# ---------------------------------------------------------------- contract 1.2: frame times (read stamps)

class ManualNs:
    """A CLOCK_MONOTONIC stand-in (ns) that only the test (and TimedBus) moves."""

    def __init__(self, now=1_000_000_000):
        self.now = now

    def __call__(self):
        return self.now


class TimedBus(FakeBus):
    """The fake bus on a ManualNs: each request and MIT frame takes 100 ns to go out, and a poll returns
    ``POLL_NS`` after it starts (the answers come in meanwhile). It logs when each went out / completed."""

    POLL_NS = 5_000_000

    def __init__(self, ns, start=START, **kw):
        super().__init__(HW, start_joints=start, **kw)
        self.ns = ns
        self.sends, self.requests, self.polls = [], [], []

    def request(self, joint):
        sent = super().request(joint)
        if sent:
            self.requests.append((joint, self.ns.now))
            self.ns.now += 100
        return sent

    def send_mit(self, joint, pos, vel, kp, kd, tau):
        self.sends.append((joint, self.ns.now))
        self.ns.now += 100
        super().send_mit(joint, pos, vel, kp, kd, tau)

    def poll(self):
        self.ns.now += self.POLL_NS
        super().poll()
        self.polls.append(self.ns.now)


def timed(enabled=True, **kw):
    ns = ManualNs()
    bus = TimedBus(ns, **kw)
    _, arm, ad, clock = make(bus=bus, enabled=enabled, mono_ns=ns)
    return bus, arm, ad, clock


def test_joint_stamp_is_the_send_time_of_the_command_the_frames_answer():
    bus, arm, ad, clock = timed()
    hold = bus.sends[-6:]  # enable's hold: the requests this cycle's frames answer
    js, status, read_ns = ad.tick(clock())
    assert read_ns == hold[0][1] == min(t for _, t in hold)  # the oldest frame: joint1, sent first
    assert ad.q_read_uncertainty_ns == bus.polls[-1] - hold[0][1]  # poll time - send time
    cycle1 = bus.sends[-6:]  # this cycle's drive: answered in the next read
    assert cycle1[0][1] >= bus.polls[-1]  # sent after the read
    clock.sleep(PERIOD)
    bus.ns.now += 20_000_000
    js, status, read_ns = ad.tick(clock())
    assert read_ns == cycle1[0][1] and ad.read_ns == read_ns
    assert ad.q_read_uncertainty_ns == ad.read_uncertainty_ns == bus.polls[-1] - cycle1[0][1] > 20_000_000


def test_stale_frame_keeps_its_send_time_and_uncertainty():
    bus, arm, ad, clock = timed()
    ad.tick(clock())
    cycle1 = dict(bus.sends[-6:])
    clock.sleep(PERIOD)
    ad.tick(clock())  # every motor answered cycle 1
    poll2 = bus.polls[-1]
    cycle2 = dict(bus.sends[-6:])
    bus.freeze("joint4")  # no fresh frame from joint4 from here on
    for _ in range(2):
        clock.sleep(PERIOD)
        js, status, read_ns = ad.tick(clock())
        assert read_ns == cycle1["joint4"]  # joint4's last fresh frame answered cycle 1's command
        assert ad.q_read_uncertainty_ns == poll2 - cycle1["joint4"]
    bus.frozen.clear()
    clock.sleep(PERIOD)
    js, status, read_ns = ad.tick(clock())
    assert read_ns > cycle2["joint1"] and ad.read_ns == read_ns  # fresh again: the newest commands


def test_read_only_stamp_is_the_send_time_of_the_read_request():
    bus, arm, ad, clock = timed(enabled=False)
    n = len(bus.requests)
    js, status, read_ns = ad.tick(clock())
    asked = bus.requests[n:]
    assert [j for j, _ in asked] == list(HW.joints)  # one request per motor, motors off
    assert read_ns == asked[0][1]
    assert ad.q_read_uncertainty_ns == bus.polls[-1] - asked[0][1]
    assert bus.commands == []  # nothing that moves


def test_a_failed_send_keeps_the_older_send_time():
    bus, arm, ad, clock = timed()
    ad.tick(clock())
    cycle1 = dict(bus.sends[-6:])
    real = bus.send_mit

    def failing(joint, *a):
        if joint == "joint1":
            raise OSError("bus down")
        real(joint, *a)

    bus.send_mit = failing
    clock.sleep(PERIOD)
    with pytest.raises(OSError):
        ad.tick(clock())  # read (answers to cycle 1), then the drive fails on joint1
    bus.send_mit = real
    clock.sleep(PERIOD)
    js, status, read_ns = ad.tick(clock())
    # joint1's frame is fresh on the fake bus, but its last request that went out is cycle 1's
    assert read_ns == cycle1["joint1"]


def test_no_read_time_until_every_motor_has_answered():
    bus = FakeBus(HW, start_joints=START)
    bus.freeze("joint3")
    clock = FakeClock()
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep)
    arm.start(enable=False)
    ad = B601Adapter(arm, make_core(DESC), CHAIN, False, wall=clock)
    assert arm.q_read_ns is None and arm.q_read_uncertainty_ns is None
    js, status, read_ns = ad.tick(clock())
    assert read_ns is None and ad.read_ns is None and ad.read_uncertainty_ns == 0
    bus.frozen.clear()
    js, status, read_ns = ad.tick(clock() + 1.0)
    assert read_ns is not None and ad.read_ns == read_ns


def test_adapter_read_ns_is_the_newest_and_never_decreases():
    bus, arm, ad, clock = make()
    reads = []
    for _ in range(5):
        ad.tick(clock())
        reads.append(ad.read_ns)
        clock.sleep(PERIOD)
    assert reads == sorted(reads) and reads[0] is not None


# ---------------------------------------------------------------- contract 1.2 with the gripper: its frame time

def timed_gripper(enabled=True, opening=0.6):
    """The adapter with the gripper on a TimedBus: every request and frame, motor 7's too, has its own send time."""
    ns = ManualNs()
    bus = TimedBus(ns, gripper_start=opening)
    clock = FakeClock()
    grip = GripperMotor(bus, G, HW.max_temperature_c, HW.stale_feedback_ticks, HW.tracking_breach_ticks,
                        period=PERIOD)
    arm = ArmController(bus, HW, LOWER, UPPER, VMAX, clock=clock, sleep=clock.sleep, gripper=grip, mono_ns=ns)
    arm.start(enable=enabled)
    ad = B601Adapter(arm, make_core(DESC), CHAIN, enabled, wall=clock)
    ad.start_gripper()
    return bus, arm, ad, clock


def test_gripper_frame_time_is_the_send_time_of_its_frame_and_stamps_the_status():
    bus, arm, ad, clock = timed_gripper()
    hold = dict(bus.sends[-7:])  # enable: the joints' hold frames, then the gripper's
    assert list(hold)[-1] == GRIPPER
    js, status, read_ns = ad.tick(clock())
    assert read_ns == hold["joint1"]  # the joint state: the oldest joint frame, as without a gripper
    assert arm.gripper_read_ns == hold[GRIPPER] > read_ns
    assert arm.gripper_read_uncertainty_ns == bus.polls[-1] - hold[GRIPPER]
    # arm_status with a gripper: when end_effector.position was read (contract 1.2)
    assert ad.read_ns == hold[GRIPPER] and ad.read_uncertainty_ns == arm.gripper_read_uncertainty_ns


def test_read_only_gripper_stamp_is_the_send_time_of_its_read_request():
    bus, arm, ad, clock = timed_gripper(enabled=False)
    n = len(bus.requests)
    ad.tick(clock())
    asked = dict(bus.requests[n:])
    assert list(asked) == list(HW.joints) + [GRIPPER]  # motor 7 is asked too, after the joints
    assert arm.gripper_read_ns == asked[GRIPPER] == ad.read_ns
    assert arm.gripper_read_uncertainty_ns == bus.polls[-1] - asked[GRIPPER]
    assert bus.commands == []


def test_stale_gripper_frame_keeps_its_time():
    bus, arm, ad, clock = timed_gripper()
    ad.tick(clock())
    sent = [t for j, t in bus.sends if j == GRIPPER][-1]  # this cycle's gripper frame
    clock.sleep(PERIOD)
    ad.tick(clock())
    assert arm.gripper_read_ns == sent
    bus.freeze(GRIPPER)  # no fresh frame from motor 7 from here on
    for _ in range(2):
        clock.sleep(PERIOD)
        ad.tick(clock())
        assert arm.gripper_read_ns == sent == ad.read_ns


def test_gripper_mode_none_sends_no_frame_and_keeps_no_send_time():
    # the gripper sends nothing in mode "none" (read only): no frame, so no send time is taken for it
    bus, arm, ad, clock = timed_gripper(enabled=False)
    assert arm.gripper.mode == "none"
    assert arm.gripper.send(clock()) is False
    arm.gripper.hold(0.5)
    assert arm.gripper.send(clock()) is True and bus.sends[-1][0] == GRIPPER
