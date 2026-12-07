"""tools/gripper_check.py (bring-up step P9.3: the first powered gripper moves) on the fake bus and the stand-in
motorbridge: only motor 7 is ever on the bus, small steps at low effort, refusals before any enable, the end
always disables."""

import signal
import sys
from dataclasses import replace

import pytest
from conftest import FakeClock
from test_motorbridge_bus import HW, MOVES, FakeCounter, stub  # noqa: F401  (stub is a fixture)

from b601_rs_node.bus import GRIPPER, FakeBus
from tools import gripper_check
from tools.gripper_check import gripper_bus, main, run

CAL = replace(HW, gripper=replace(HW.gripper, calibrated=True))  # as after P9.1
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
    ("calibrated", HW, 1.0, [0.9], 0.0),  # the repository's config before P9.1
    ("outside", CAL, 1.3, [1.0], 0.0),  # reads 0.3 past open: the calibration does not match
    ("step", CAL, 1.0, [0.6], 0.0),  # 0.4 from the reading in one step
    ("step", CAL, 1.0, [0.9, 0.5], 0.0),  # 0.4 between two targets
    ("target", CAL, 1.0, [1.1], 0.0),
    ("effort", CAL, 1.0, [0.9], 1.5),
])
def test_refused_before_any_enable(why, hw, start, targets, effort):
    bus = fake(start)
    res, lines = go(bus, targets=targets, effort=effort, hw=hw)
    assert res["verdict"] == "REFUSED" and why in res["reason"]
    assert bus.enable_calls == 0 and bus.commands == []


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


def test_only_motor_7_on_the_real_bus(stub, monkeypatch):  # noqa: F811
    """The stand-in motorbridge: the bus the tool builds registers motor 7 alone, so the controller's enable_all /
    disable_all and every frame reach motor 7 only; joints 1-6 get nothing, not even a read."""
    log, _ = stub
    made, mb = [], sys.modules["motorbridge"]
    make = mb.Controller
    monkeypatch.setattr(mb, "Controller", lambda channel: made.append(make(channel)) or made[-1])
    res, lines = go(gripper_bus(CAL, counter=FakeCounter()), targets=(0.9,))
    assert len(made) == 1 and [m.can_id for m in made[0].motors] == [CAL.gripper.can_id]
    # the stub never moves and the counter counts no frame once enabled: link_lost after stale_feedback_ticks
    assert {e[1] for e in log if len(e) > 1} == {CAL.gripper.can_id}
    assert ("enable_all",) in log and {e[0] for e in log} & MOVES
    assert log[-1] == ("close",)
    assert res["verdict"] == "FAIL" and "link_lost" in res["reason"]


def test_command_line_refuses_the_uncalibrated_repository_config(stub, monkeypatch):  # noqa: F811
    log, _ = stub
    monkeypatch.setattr(gripper_check, "gripper_bus", lambda hw: gripper_bus(hw, counter=FakeCounter()))
    assert main(["--targets", "0.9"]) == 2
    assert not ({e[0] for e in log} & MOVES)


def test_command_line_runs_on_a_calibrated_config(stub, monkeypatch, tmp_path, capsys):  # noqa: F811
    log, _ = stub
    src = (gripper_check.REPO / "config" / "b601_rs.hw.yaml").read_text()
    hw_file = tmp_path / "hw.yaml"
    hw_file.write_text(src.replace("calibrated: false", "calibrated: true"))
    monkeypatch.setattr(gripper_check, "gripper_bus", lambda hw: gripper_bus(hw, counter=FakeCounter()))
    # stub motor 7 reads 0.7 rad: opening 0.8917; one step of 0.05 (the stub never follows: link_lost, FAIL)
    code = main(["--hw", str(hw_file), "--targets", "0.85", "--pause", "0"])
    out = capsys.readouterr().out
    assert code == 1 and "gripper_check: FAIL" in out
    assert {e[1] for e in log if len(e) > 1} == {CAL.gripper.can_id}
