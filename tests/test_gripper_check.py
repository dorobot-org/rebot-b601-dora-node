"""tools/gripper_check.py (bring-up step P9.3: the first powered gripper moves) on the fake bus and the stand-in
motorbridge: only motor 7 is ever on the bus, small steps at low effort, refusals before any enable, the end
always disables."""

import os
import signal
import sys
from dataclasses import replace

import pytest
from conftest import FakeClock
from test_motorbridge_bus import HW, MOVES, FakeCounter, stub  # noqa: F401  (stub is a fixture)

from b601_rs_node.bus import GRIPPER, FakeBus
from tools import gripper_check
from tools.gripper_check import gripper_bus, main, run

CAL = replace(HW, gripper=replace(HW.gripper, calibrated=True))  # as after P9.1 (the repository's config since)
UNCAL = replace(HW, gripper=replace(HW.gripper, calibrated=False))  # as before it
ONLY_GRIPPER = replace(CAL, motors=())  # what the tool puts on the bus
KP_MIN = CAL.gripper.kp_min


def fake(start=1.0, obj=None):
    return FakeBus(ONLY_GRIPPER, [], gripper_start=start, gripper_object=obj)


def go(bus, targets=(0.9, 0.8, 0.9, 1.0), effort=0.0, pause=0.2, hw=CAL, sleep_hook=None):
    clock, lines = FakeClock(), []

    def sleep(s):
        clock.sleep(s)
        if sleep_hook:
            sleep_hook(clock.t)

    res = run(hw, list(targets), effort=effort, pause=pause, out=lines.append, bus=bus, clock=clock, sleep=sleep)
    return res, lines


def test_small_moves_at_low_effort_reach_and_pass():
    bus = fake(1.0)
    res, lines = go(bus)
    assert res["verdict"] == "PASS", lines
    assert [s["result"] for s in res["steps"]] == ["reached"] * 4
    for s, t in zip(res["steps"], [0.9, 0.8, 0.9, 1.0]):
        assert abs(s["end"] - t) <= CAL.gripper.reached_tol  # judged reached within reached_tol ...
        assert s["settled"] == pytest.approx(t)  # ... and at the target after the pause
    frames = bus.commands
    assert frames and {f[0] for f in frames} == {GRIPPER}  # nothing but motor 7
    assert {f[3] for f in frames} == {KP_MIN}  # effort 0: kp_min, the lowest force, in every frame
    assert bus.enable_calls == 1 and not bus.enabled  # enabled once, disabled at the end
    assert lines[-1].startswith("gripper_check: PASS")
    assert any("motor 7 disabled" in line for line in lines)


def test_the_start_holds_where_it_reads_no_jump():
    bus = fake(0.97)
    res, lines = go(bus, targets=(0.9,))
    first = bus.commands[0]
    assert first[1] == pytest.approx(CAL.gripper.to_motor(0.97))  # the first frame holds the reading itself
    assert res["start_moved"] == pytest.approx(0.0)
    assert res["verdict"] == "PASS"


def test_jump_during_the_start_hold_fails():
    bus = fake(1.0)
    pushed = []

    def hook(t):
        if t > 0.3 and not pushed:  # the jaws slip 0.1 during the start hold and stay there
            pushed.append(t)
            bus.move_gripper_by_hand(0.9)
            bus.stuck.add(GRIPPER)

    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "FAIL"
    assert "start hold" in res["reason"]
    assert res["steps"] == []  # no step after a failed start
    assert not bus.enabled


def test_blocked_in_free_air_fails_and_stops():
    bus = fake(1.0, obj=0.85)  # something in the jaws (or too little force): the close stops at 0.85
    res, lines = go(bus)
    assert res["verdict"] == "FAIL"
    assert [s["result"] for s in res["steps"]] == ["reached", "blocked"]  # stops at the first failed step
    assert res["steps"][-1]["end"] == pytest.approx(0.85)
    assert "blocked" in res["reason"] and "step 2" in res["reason"]
    assert not bus.enabled


def test_a_fault_damps_then_disables():
    bus = fake(1.0)

    def hook(t):
        if t > 1.5:
            bus.temps[GRIPPER] = 80.0  # above max_temperature_c (70)

    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "FAIL" and "over_temperature:gripper" in res["reason"]
    assert bus.commands[-1][3] == 0.0  # the last frame damps (kp 0)
    assert not bus.enabled
    assert any("FAULT" in line for line in lines)


def test_ctrl_c_disables():
    bus = fake(1.0)

    def hook(t):
        if t > 1.2:
            raise KeyboardInterrupt

    before = signal.getsignal(signal.SIGINT)
    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "FAIL" and "interrupted" in res["reason"]
    assert not bus.enabled
    assert signal.getsignal(signal.SIGINT) is before  # put back after the disable


@pytest.mark.parametrize("why, hw, start, targets, effort", [
    ("calibrated", UNCAL, 1.0, [0.9], 0.0),  # a config before P9.1
    ("outside", CAL, 1.3, [1.0], 0.0),  # reads 0.3 past open: the calibration does not match
    ("step", CAL, 1.0, [0.6], 0.0),  # 0.4 from the reading in one step
    ("step", CAL, 1.0, [0.9, 0.5], 0.0),  # 0.4 between two targets
    ("target", CAL, 1.0, [1.1], 0.0),
    ("effort", CAL, 1.0, [0.9], 1.5),
    ("smaller", CAL, 0.92, [0.9], 0.0),  # 0.02 from the reading: no motion to see, "reached" at once
    ("smaller", CAL, 1.0, [0.9, 0.88], 0.0),
])
def test_refused_before_any_enable(why, hw, start, targets, effort):
    bus = fake(start)
    res, lines = go(bus, targets=targets, effort=effort, hw=hw)
    assert res["verdict"] == "REFUSED" and why in res["reason"]
    assert bus.enable_calls == 0 and bus.commands == []


@pytest.mark.parametrize("pause", [float("nan"), float("inf"), -1.0, 60.0])
def test_refused_pause(pause):
    bus = fake(1.0)
    res, lines = go(bus, pause=pause)
    assert res["verdict"] == "REFUSED" and "pause" in res["reason"]
    assert bus.enable_calls == 0


@pytest.mark.parametrize("how", ["silent", "frozen"])
def test_refused_when_motor_7_does_not_answer(how):
    bus = FakeBus(ONLY_GRIPPER, [], gripper_start=1.0)
    if how == "silent":
        bus.silent.add(GRIPPER)  # no state at all
    else:
        bus.freeze(GRIPPER)  # a state, but no fresh frame for this read
    res, lines = go(bus)
    assert res["verdict"] == "REFUSED" and "answer" in res["reason"]
    assert bus.enable_calls == 0


class Broken(FakeBus):
    """A bus whose `where` step raises (e.g. the raw CAN socket cannot be opened)."""

    def __init__(self, where):
        super().__init__(ONLY_GRIPPER, [], gripper_start=1.0)
        self.where = where

    def open(self):
        if self.where == "open":
            raise OSError("no such device can0")

    def enable_all(self):
        super().enable_all()
        if self.where == "enable":
            raise OSError("enable failed partway")


@pytest.mark.parametrize("where, verdict", [("open", "REFUSED"), ("enable", "FAIL")])
def test_an_error_is_reported_and_motor_7_disabled(where, verdict):
    bus = Broken(where)
    res, lines = go(bus)
    assert res["verdict"] == verdict and "OSError" in res["reason"]
    assert bus.disable_calls >= 1 and not bus.enabled  # closed (disabled) whatever happened
    assert lines[-1].startswith(f"gripper_check: {verdict}")
    assert any("motor 7 disabled" in line for line in lines) == (where == "enable")  # said once it may be on


def test_refused_when_already_too_hot():
    bus = fake(1.0)
    bus.temps[GRIPPER] = 75.0
    res, lines = go(bus)
    assert res["verdict"] == "REFUSED" and "over_temperature:gripper" in res["reason"]
    assert bus.enable_calls == 0


STUB_OPENING = CAL.gripper.to_opening(0.7)  # the stand-in motorbridge's motor 7 sits at 0.7 rad
NEAR = STUB_OPENING - 0.1 if STUB_OPENING >= 0.1 else STUB_OPENING + 0.1  # one small step from that reading


def test_only_motor_7_on_the_real_bus(stub, monkeypatch):  # noqa: F811
    """The stand-in motorbridge: the bus the tool builds registers motor 7 alone, so the controller's enable_all /
    disable_all and every frame reach motor 7 only; joints 1-6 get nothing, not even a read."""
    log, _ = stub
    made, mb = [], sys.modules["motorbridge"]
    make = mb.Controller
    monkeypatch.setattr(mb, "Controller", lambda channel: made.append(make(channel)) or made[-1])
    res, lines = go(gripper_bus(CAL, counter=FakeCounter()), targets=(NEAR,))
    assert len(made) == 1 and [m.can_id for m in made[0].motors] == [CAL.gripper.can_id]
    # the stub never moves and the counter counts no frame once enabled: link_lost after stale_feedback_ticks
    assert {e[1] for e in log if len(e) > 1} == {CAL.gripper.can_id}
    assert not [e for e in log if len(e) == 1 and e[0] != "close"]  # no controller-wide enable_all / disable_all
    assert ("enable", 7) in log and ("mode", 7) in log
    assert log[-2:] == [("disable", 7), ("close",)]  # the last frame disables motor 7 (it answers it)
    assert res["verdict"] == "FAIL" and "link_lost" in res["reason"]


def test_command_line_refuses_an_uncalibrated_config(stub, monkeypatch, tmp_path, capsys):  # noqa: F811
    log, _ = stub
    src = (gripper_check.REPO / "config" / "b601_rs.hw.yaml").read_text()
    assert src.count("calibrated: true") == 1
    hw_file = tmp_path / "hw.yaml"
    hw_file.write_text(src.replace("calibrated: true", "calibrated: false"))
    monkeypatch.setattr(gripper_check, "gripper_bus", lambda hw: gripper_bus(hw, counter=FakeCounter()))
    assert main(["--hw", str(hw_file), "--targets", f"{NEAR:.4f}"]) == 2
    assert "gripper_check: REFUSED (gripper.calibrated is false" in capsys.readouterr().out
    assert not ({e[0] for e in log} & MOVES)


def test_command_line_runs_on_the_repository_config(stub, monkeypatch, capsys):  # noqa: F811
    log, _ = stub
    monkeypatch.setattr(gripper_check, "gripper_bus", lambda hw: gripper_bus(hw, counter=FakeCounter()))
    # calibrated since P9.1; one small step from the stub's reading (the stub never follows: link_lost, FAIL)
    code = main(["--targets", f"{NEAR:.4f}", "--pause", "0"])
    out = capsys.readouterr().out
    assert code == 1 and "gripper_check: FAIL" in out and "link_lost" in out
    assert {e[1] for e in log if len(e) > 1} == {CAL.gripper.can_id}


class Closing(FakeBus):
    """A bus whose close (the disable) fails, raises, or gets a second interrupt while it runs."""

    def __init__(self, how):
        super().__init__(ONLY_GRIPPER, [], gripper_start=1.0)
        self.how = how

    def close(self, disable=True):
        if self.how == "raises":
            raise OSError("counter socket gone")
        if self.how == "second SIGINT":
            os.kill(os.getpid(), signal.SIGINT)  # ignored: the disable goes on
        sent = super().close(disable)
        return False if self.how == "fails" else sent


@pytest.mark.parametrize("how", ["fails", "raises"])
def test_a_failed_disable_is_never_a_pass(how):
    bus = Closing(how)
    res, lines = go(bus)
    assert res["verdict"] == "FAIL" and "disable" in res["reason"]
    assert any("WARNING" in line and "cut the 48 V" in line for line in lines)
    assert lines[-1].startswith("gripper_check: FAIL")


def test_a_second_sigint_during_the_disable_is_ignored():
    bus = Closing("second SIGINT")
    fired = []

    def hook(t):
        if t > 1.2 and not fired:
            fired.append(t)
            os.kill(os.getpid(), signal.SIGINT)  # the first press: ends the check

    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "FAIL" and "SIGINT" in res["reason"]
    assert bus.disable_calls >= 1 and not bus.enabled
    assert any("motor 7 disabled" in line for line in lines)


@pytest.mark.parametrize("sig", [signal.SIGTERM, signal.SIGHUP])
def test_sigterm_and_sighup_end_it_like_ctrl_c(sig):
    bus = fake(1.0)
    before = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP)}
    fired = []

    def hook(t):
        if t > 1.2 and not fired:
            fired.append(t)
            os.kill(os.getpid(), sig)

    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "FAIL" and sig.name in res["reason"]
    assert not bus.enabled
    assert {s: signal.getsignal(s) for s in before} == before  # put back afterwards


def test_ctrl_c_before_the_enable_is_a_refusal():
    class Interrupted(FakeBus):
        def request(self, joint):
            raise KeyboardInterrupt

    bus = Interrupted(ONLY_GRIPPER, [], gripper_start=1.0)
    res, lines = go(bus)
    assert res["verdict"] == "REFUSED" and "interrupted" in res["reason"]
    assert bus.enable_calls == 0


def test_dead_time_is_not_blocked():
    # the jaws start following 0.6 s after the step's command (dead time): the node's GripperCore waits its start
    # grace (1 s) before it calls a gripper that has not moved blocked, and so does the check
    bus = fake(1.0)

    def hook(t):
        if 1.0 < t < 1.6:
            bus.stuck.add(GRIPPER)
        else:
            bus.stuck.discard(GRIPPER)

    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "PASS", lines
    assert res["steps"][0]["seconds"] > 0.6


def test_blocked_reports_the_gap_and_the_torque_at_the_stop():
    bus = fake(1.0, obj=0.85)
    res, lines = go(bus)
    step = res["steps"][-1]
    assert step["gap"] == pytest.approx(0.05)  # 0.85 measured, 0.80 commanded
    g = CAL.gripper
    assert step["torque_end_nm"] == pytest.approx(g.kp_min * 0.05 * abs(g.open_pos - g.closed_pos), rel=0.01)
    assert "gap 0.050" in res["reason"]


def test_drift_after_reached_fails():
    bus = fake(1.0)
    done = []

    def hook(t):  # during step 1's pause the jaws are pushed to 0.95 and stay there
        if t > 1.15 and not done:
            done.append(t)
            bus.move_gripper_by_hand(0.95)
            bus.stuck.add(GRIPPER)

    res, lines = go(bus, sleep_hook=hook)
    assert res["verdict"] == "FAIL" and "settled" in res["reason"]
    assert len(res["steps"]) == 1


def test_a_signal_as_the_disable_begins_is_ignored(monkeypatch):
    # a first SIGINT delivered just as the finally starts the disable (the check itself done): ignored, the disable
    # runs, the verdict stands
    bus = fake(1.0)
    close = gripper_check._close

    def late(*a):
        os.kill(os.getpid(), signal.SIGINT)
        return close(*a)

    monkeypatch.setattr(gripper_check, "_close", late)
    res, lines = go(bus)
    assert res["verdict"] == "PASS" and not bus.enabled
    assert lines[-2:] == ["[gripper_check] motor 7 disabled", lines[-1]] and lines[-1].startswith("gripper_check: PASS")


def test_a_signal_inside_an_error_handler_still_returns_a_verdict(monkeypatch):
    # an error after the enable, and the first SIGINT while it is being reported: disabled, run returns, no traceback
    bus = Broken("enable")
    end = gripper_check._end
    fired = []

    def interrupted(res, verdict, reason):
        if "OSError" in reason and not fired:
            fired.append(reason)
            os.kill(os.getpid(), signal.SIGINT)
        return end(res, verdict, reason)

    monkeypatch.setattr(gripper_check, "_end", interrupted)
    res, lines = go(bus)
    assert fired and res["verdict"] == "FAIL" and "interrupted (SIGINT)" in res["reason"]
    assert not bus.enabled and lines[-1].startswith("gripper_check: FAIL")


def test_dead_time_after_a_previous_step_is_not_blocked():
    # step 2's jaws start following 0.6 s late: GripperCore is fed every reading (the pause included), as the node
    # feeds it, so the step starts where the gripper settled and the start grace applies
    bus = fake(1.0)

    def hook(t):
        if 1.5 < t < 2.1:  # step 1 reached about 1.08 s, its 0.5 s pause ends about 1.58 s: step 2 starts stuck
            bus.stuck.add(GRIPPER)
        else:
            bus.stuck.discard(GRIPPER)

    res, lines = go(bus, pause=0.5, sleep_hook=hook)
    assert res["verdict"] == "PASS", lines
    assert res["steps"][1]["seconds"] > 0.4
    # the premise: step 1 was judged reached before the jaws settled (a GripperCore not fed during the pause would
    # start step 2 from that older reading)
    assert abs(res["steps"][0]["end"] - res["steps"][0]["settled"]) > CAL.gripper.stall_eps


def test_off_the_main_thread_is_refused_with_a_verdict():
    import threading

    bus, box = fake(1.0), {}
    t = threading.Thread(target=lambda: box.update(r=go(bus)))
    t.start()
    t.join(10)
    res, lines = box["r"]
    assert res["verdict"] == "REFUSED" and "ValueError" in res["reason"]
    assert bus.enable_calls == 0 and lines[-1].startswith("gripper_check: REFUSED")


def test_signals_stay_handled_until_the_verdict_is_printed():
    bus, seen = fake(1.0), []
    before = signal.getsignal(signal.SIGINT)

    def out(line):
        seen.append((line, signal.getsignal(signal.SIGINT)))

    clock = FakeClock()
    run(CAL, [0.9, 1.0], pause=0.1, out=out, bus=bus, clock=clock, sleep=clock.sleep)
    assert seen[-1][0].startswith("gripper_check: PASS")
    assert isinstance(seen[-1][1], gripper_check._Interrupts)  # still the tool's handler at the verdict
    assert signal.getsignal(signal.SIGINT) is before  # put back after it


def test_a_signal_while_the_handlers_go_in_is_refused_and_every_one_comes_out(monkeypatch):
    # the first SIGINT lands just as SIGTERM's handler went in (before run noted it): REFUSED, nothing enabled, and
    # every handler put back, SIGTERM's too
    bus = fake(1.0)
    before = {s: signal.getsignal(s) for s in gripper_check.SIGNALS}
    real, installed = signal.signal, []

    def install(s, h):
        old = real(s, h)
        if isinstance(h, gripper_check._Interrupts):
            installed.append(s)
            if s == signal.SIGTERM:
                raise KeyboardInterrupt
        return old

    monkeypatch.setattr(signal, "signal", install)
    res, lines = go(bus)
    assert installed == [signal.SIGINT, signal.SIGTERM]
    assert res["verdict"] == "REFUSED" and "interrupted" in res["reason"] and bus.enable_calls == 0
    assert {s: signal.getsignal(s) for s in gripper_check.SIGNALS} == before


def test_a_late_sigint_as_the_handlers_come_out_leaves_none_of_them_behind(monkeypatch):
    # one Ctrl-C press arriving as several: a SIGINT after its own handler is back raises (Python's handler), after
    # the verdict; SIGINT's handler goes back last, so SIGTERM's and SIGHUP's are back by then
    bus = fake(1.0)
    before = {s: signal.getsignal(s) for s in gripper_check.SIGNALS}
    real = signal.signal

    def restore(s, h):
        old = real(s, h)
        if s == signal.SIGINT and not isinstance(h, gripper_check._Interrupts):
            raise KeyboardInterrupt
        return old

    monkeypatch.setattr(signal, "signal", restore)
    lines = []
    clock = FakeClock()
    with pytest.raises(KeyboardInterrupt):
        run(CAL, [0.9, 1.0], pause=0.1, out=lines.append, bus=bus, clock=clock, sleep=clock.sleep)
    assert lines[-1].startswith("gripper_check: PASS") and not bus.enabled
    assert {s: signal.getsignal(s) for s in gripper_check.SIGNALS} == before
