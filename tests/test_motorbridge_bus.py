"""MotorBridgeBus against a stand-in motorbridge module (no CAN): what it puts on the bus in each mode.

RobStride has no "send me a status frame" command (motorbridge's request_feedback is a no-op for it). A motor
answers a disable frame with one, so with the motors off the bus reads by sending disable; once they are
enabled, every MIT command is answered and nothing extra is sent.
"""

import sys
import types
from pathlib import Path

import pytest

from b601_rs_node.bus import MotorBridgeBus
from b601_rs_node.hwconfig import load_hw_config

HW = load_hw_config(Path(__file__).resolve().parents[1] / "config" / "b601_rs.hw.yaml")


class Timeout(RuntimeError):
    pass


class StubMotor:
    def __init__(self, log, can_id, answers=True):
        self.log, self.can_id, self.answers = log, can_id, answers
        self.state = None
        self.pos = 0.1 * can_id

    def disable(self):
        self.log.append(("disable", self.can_id))
        if not self.answers:
            raise Timeout("control ack timeout")
        self.state = types.SimpleNamespace(pos=self.pos, vel=0.0, torq=0.0, t_mos=30.0, status_code=0)

    def enable(self):
        self.log.append(("enable", self.can_id))

    def send_mit(self, *args):
        self.log.append(("mit", self.can_id))

    def request_feedback(self):
        self.log.append(("request_feedback", self.can_id))

    def ensure_mode(self, *args):
        self.log.append(("mode", self.can_id))

    def get_state(self):
        return self.state


class StubController:
    def __init__(self, log, silent):
        self.log, self.silent, self.motors = log, silent, []

    def add_robstride_motor(self, can_id, feedback_id, model):
        m = StubMotor(self.log, can_id, answers=can_id not in self.silent)
        self.motors.append(m)
        return m

    def enable_all(self):
        self.log.append(("enable_all",))

    def disable_all(self):
        self.log.append(("disable_all",))

    def poll_feedback_once(self):
        pass

    def close(self):
        self.log.append(("close",))


@pytest.fixture
def stub(monkeypatch):
    log, silent = [], set()
    mod = types.ModuleType("motorbridge")
    mod.Controller = lambda channel: StubController(log, silent)
    mod.Mode = types.SimpleNamespace(MIT="MIT")
    mod.CallError = Timeout
    monkeypatch.setitem(sys.modules, "motorbridge", mod)
    return log, silent


MOVES = {"enable", "enable_all", "mit", "mode"}


def test_read_only_reads_by_disable_and_never_moves(stub):
    log, _ = stub
    bus = MotorBridgeBus(HW)
    bus.open()
    bus.request_all()
    bus.poll()
    states = [bus.state(m.joint) for m in HW.motors]
    assert all(s is not None and s[3] for s in states)
    assert [s[0] for s in states] == pytest.approx([0.1 * m.can_id for m in HW.motors])
    assert {e[0] for e in log} <= {"disable"}
    assert [e[1] for e in log] == [m.can_id for m in HW.motors]


def test_read_only_unanswered_motor_is_not_fresh(stub):
    log, silent = stub
    silent.add(3)
    bus = MotorBridgeBus(HW)
    bus.open()
    bus.request_all()  # joint3 never answers: no state at all
    assert bus.state("joint3") is None
    assert bus.state("joint2")[3]


def test_read_only_old_state_is_not_fresh(stub):
    log, silent = stub
    bus = MotorBridgeBus(HW)
    bus.open()
    bus.request_all()
    assert bus.state("joint3")[3]
    bus.ctrl.motors[2].answers = False  # answered once, then went quiet: the stored state is old
    bus.request_all()
    assert bus.state("joint3")[3] is False
    assert bus.state("joint2")[3] is True


def test_enabled_sends_nothing_extra_to_read(stub):
    log, _ = stub
    bus = MotorBridgeBus(HW, counter=FakeCounter())
    bus.open()
    bus.request_all()
    bus.set_mode_mit()
    bus.enable_all()
    log.clear()
    bus.request_all()
    assert log == []


def test_close_disables(stub):
    log, _ = stub
    bus = MotorBridgeBus(HW, counter=FakeCounter())
    bus.open()
    bus.enable_all()
    assert bus.close() is True  # the disable went out
    assert ("disable_all",) in log and log[-1] == ("close",)


class FakeCounter:
    def __init__(self):
        self.pending, self.opened, self.closed = {}, False, False

    def open(self):
        self.opened = True

    def drain(self):
        out, self.pending = self.pending, {}
        return out

    def close(self):
        self.closed = True


def test_enabled_fresh_means_a_status_frame_this_tick(stub):
    counter = FakeCounter()
    bus = MotorBridgeBus(HW, counter=counter)
    bus.open()
    bus.request_all()  # read once with the motors off: every motor now has a stored state
    bus.set_mode_mit()
    assert not counter.opened  # reading with the motors off does not need it
    bus.enable_all()
    assert counter.opened
    counter.pending = {1: (1, 0), 4: (3, 0)}
    bus.request_all()
    bus.poll()
    fresh = {m.joint: bus.state(m.joint)[3] for m in HW.motors}
    assert fresh == {"joint1": True, "joint2": False, "joint3": False, "joint4": True, "joint5": False,
                     "joint6": False}
    bus.poll()  # nothing new arrived: nothing is fresh, although the stored states are unchanged
    assert not any(bus.state(m.joint)[3] for m in HW.motors)
    bus.close()
    assert counter.closed


def test_close_survives_a_dead_interface(stub, capsys):
    # 2026-12-02: the USB hub dropped, can0 went down; disable_all raised from close() and hid the real error
    log, _ = stub
    bus = MotorBridgeBus(HW, counter=FakeCounter())
    bus.open()

    def down():
        raise Timeout("socketcan write failed: Network is down")

    bus.ctrl.disable_all = down
    assert bus.close() is False  # the disable did not go out
    assert log[-1] == ("close",)
    assert "Network is down" in capsys.readouterr().err


def test_close_without_disable_leaves_the_motors_as_they_are(stub):
    # exit damping not finished: the motors keep the last (damp) frame; neither disable nor controller free
    # (whether motorbridge's free disables is not known) is called
    log, _ = stub
    counter = FakeCounter()
    bus = MotorBridgeBus(HW, counter=counter)
    bus.open()
    bus.enable_all()
    log.clear()
    bus.close(disable=False)
    assert ("disable_all",) not in log and ("close",) not in log
    assert counter.closed


def test_gripper_motor_added_only_when_asked(stub):
    log, _ = stub
    added = []
    for asked in (False, True):
        bus = MotorBridgeBus(HW, gripper=asked)
        assert bus.has_gripper is asked
        bus.open()
        added.append([m.can_id for m in bus.ctrl.motors])
        assert ("gripper" in bus.motors) is asked
    assert added[0] == [m.can_id for m in HW.motors]
    assert added[1] == [m.can_id for m in HW.motors] + [0x07]


def test_gripper_requires_a_gripper_section(stub):
    import dataclasses

    with pytest.raises(ValueError, match="gripper"):
        MotorBridgeBus(dataclasses.replace(HW, gripper=None), gripper=True)


def test_gripper_status_frames_counted(stub):
    counter = FakeCounter()
    bus = MotorBridgeBus(HW, counter=counter, gripper=True)
    bus.open()
    bus.request_all()
    bus.set_mode_mit()
    bus.enable_all()
    counter.pending = {7: (2, 0), 1: (1, 0)}
    bus.poll()
    assert bus.state("gripper")[3] is True
    assert bus.state("joint2")[3] is False
    bus.poll()
    assert bus.state("gripper")[3] is False


def test_enable_and_disable_cover_the_gripper(stub):
    log, _ = stub
    bus = MotorBridgeBus(HW, counter=FakeCounter(), gripper=True)
    bus.open()
    log.clear()
    bus.enable_all()
    bus.disable_all()
    assert log == [("enable_all",), ("disable_all",)]  # one call each, no per-motor calls


# ---------------------------------------------------------------- counting and reading one frame (contract 1.2)

def test_request_asks_one_motor_and_only_with_the_motors_off(stub):
    log, _ = stub
    bus = MotorBridgeBus(HW, counter=FakeCounter())
    bus.open()
    assert bus.request("joint2") is True  # motors off: a disable, answered with a status frame
    assert log == [("disable", 2)] and bus.state("joint2")[3] is True
    bus.set_mode_mit()
    bus.enable_all()
    log.clear()
    assert bus.request("joint2") is False  # motors on: the MIT commands are the requests
    assert log == []


class Wire:
    """Status frames of joint1 (motor 1) on the bus: our raw socket counts each one (FakeCounter.pending),
    motorbridge applies it to the motor's state when it decodes (``decode``)."""

    def __init__(self, counter, motor):
        self.counter, self.motor, self.undecoded = counter, motor, []

    def frame(self, pos):
        n, _ = self.counter.pending.get(1, (0, 0))
        self.counter.pending[1] = (n + 1, 0)
        self.undecoded.append(pos)

    def decode(self):
        if self.undecoded:
            self.motor.state = types.SimpleNamespace(pos=self.undecoded[-1], vel=0.0, torq=0.0, t_mos=30.0,
                                                     status_code=0)
            self.undecoded = []


def _enabled_with_wire(stub):
    counter = FakeCounter()
    bus = MotorBridgeBus(HW, counter=counter)
    bus.open()
    bus.request_all()
    bus.set_mode_mit()
    bus.enable_all()
    return bus, Wire(counter, bus.ctrl.motors[0])


def test_a_frame_arriving_right_after_the_decode_is_read_with_its_count(stub):
    # motorbridge decodes in poll_feedback_once; a frame comes in just after it, before our count
    bus, wire = _enabled_with_wire(stub)
    wire.frame(0.5)  # the answer to the last command
    calls = []

    def poll_feedback_once():
        calls.append(1)
        wire.decode()
        if len(calls) == 1:
            wire.frame(0.7)  # one more frame, after motorbridge decoded

    bus.ctrl.poll_feedback_once = poll_feedback_once
    bus.poll()
    pos, _, _, fresh = bus.state("joint1")
    assert fresh and pos == 0.7  # never fresh with an older position than the frames counted
    bus.poll()  # nothing new: not fresh, same frame
    assert bus.state("joint1")[3] is False and bus.state("joint1")[0] == 0.7


def test_a_frame_decoded_in_the_background_is_counted_before_it_is_read(stub):
    # motorbridge's background thread decodes at any time: a frame decoded by the time the state is read is counted
    # in this poll (not left for the next one, where it would be taken for the answer to a newer command)
    bus, wire = _enabled_with_wire(stub)
    wire.frame(0.5)
    wire.decode()
    motor = bus.ctrl.motors[0]
    reads = []

    def get_state():
        reads.append(1)
        if len(reads) == 1:
            wire.frame(0.7)
            wire.decode()  # arrives and is decoded just before this read
        return motor.state

    motor.get_state = get_state
    bus.poll()
    pos, _, _, fresh = bus.state("joint1")
    assert fresh and pos == 0.7
    bus.poll()
    assert bus.state("joint1")[3] is False and bus.state("joint1")[0] == 0.7  # counted once, not again


def test_a_frame_arriving_after_the_poll_is_neither_read_nor_counted(stub):
    bus, wire = _enabled_with_wire(stub)
    bus.ctrl.poll_feedback_once = wire.decode
    wire.frame(0.5)
    bus.poll()
    assert bus.state("joint1")[0] == 0.5 and bus.state("joint1")[3] is True
    wire.frame(0.9)  # after the poll: not in this reading, and not counted for it
    assert bus.state("joint1")[0] == 0.5
    bus.poll()
    assert bus.state("joint1")[0] == 0.9 and bus.state("joint1")[3] is True
