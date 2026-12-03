"""The CAN bus seen by ArmController: motor positions in, MIT commands out (motor units: rad).

MotorBridgeBus drives the RobStride motors through motorbridge (socketcan). FakeBus is an ideal arm for tests.
Neither ever calls anything that moves the arm on its own (no zeroing, no homing).
"""

import sys
from typing import Dict, Optional, Tuple

State = Tuple[float, float, float, bool]  # pos, vel, t_mos, fresh


class MotorBridgeBus:
    """motorbridge Controller on a socketcan channel, one RobStride motor per joint.

    Reading: RobStride has no "send a status frame" command (motorbridge's request_feedback does nothing for
    it). A motor answers every disable and every MIT frame with a status frame. So while the motors are off,
    request_all sends disable to each (it waits for the answer: an answer is fresh state, a timeout is not);
    once they are enabled, the MIT commands of each tick are answered and request_all sends nothing.

    Fresh feedback with the motors on: motorbridge keeps only the last decoded frame (no timestamp), and a
    motor holding still repeats frames exactly (bring-up P1: 50-90 % of answers), so "the state changed" is no
    test. A raw socket of our own (canwatch.StatusFrameCounter) counts each motor's status frames instead:
    fresh = at least one since the last poll. It is opened before the motors are enabled.
    """

    def __init__(self, hw, counter=None):
        self.hw = hw
        self._counter = counter
        self._frames: Dict[int, tuple] = {}
        self.ctrl = None
        self.enabled = False
        self.motors: Dict[str, object] = {}
        self._ids = {m.joint: m.can_id for m in hw.motors}
        self._answered: Dict[str, bool] = {}

    def open(self) -> None:
        import motorbridge

        self._mb = motorbridge
        self.ctrl = motorbridge.Controller(channel=self.hw.channel)
        for m in self.hw.motors:
            self.motors[m.joint] = self.ctrl.add_robstride_motor(m.can_id, m.feedback_id, m.model)

    def set_mode_mit(self) -> None:
        self.disable_all()
        for motor in self.motors.values():
            motor.ensure_mode(self._mb.Mode.MIT, 1000)

    def enable_all(self) -> None:
        if self._counter is None:
            from b601_rs_node.canwatch import StatusFrameCounter

            hosts = {m.feedback_id for m in self.hw.motors}
            if len(hosts) != 1:
                raise ValueError(f"motors answer to several host IDs {sorted(hosts)}: one expected")
            self._counter = StatusFrameCounter(self.hw.channel, hosts.pop())
        self._counter.open()  # before enabling: no counter, no power
        self._counter.drain()
        self.ctrl.enable_all()
        self.enabled = True

    def disable_all(self) -> None:
        if self.ctrl is not None:
            self.ctrl.disable_all()
        self.enabled = False

    def request_all(self) -> None:
        if self.enabled:
            return
        for joint, motor in self.motors.items():
            try:
                motor.disable()
                self._answered[joint] = True
            except self._mb.CallError:
                self._answered[joint] = False

    def poll(self) -> None:
        self.ctrl.poll_feedback_once()
        if self.enabled:
            self._frames = self._counter.drain()

    def state(self, joint: str) -> Optional[State]:
        st = self.motors[joint].get_state()
        if st is None:
            return None
        if self.enabled:
            fresh = self._frames.get(self._ids[joint], (0, 0))[0] > 0
        else:
            fresh = self._answered.get(joint, False)
        return st.pos, st.vel, st.t_mos, fresh

    def send_mit(self, joint: str, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        self.motors[joint].send_mit(pos, vel, kp, kd, tau)

    def close(self, disable: bool = True) -> bool:
        """Disable every motor and close. Returns False when the disable could not be sent (it is reported).

        ``disable=False`` (exit damping not finished): the motors keep their last frame. Only our raw socket is
        closed; neither ``disable_all`` nor the controller's free is called (whether motorbridge's free disables
        the motors is not known), the process exit releases the rest."""
        if not disable:
            if self._counter is not None:
                self._counter.close()
            return True
        sent = True
        if self.ctrl is not None:
            try:
                self.ctrl.disable_all()
            except self._mb.CallError as e:  # e.g. the interface went down: nothing more can reach the motors
                print(f"[b601_rs] WARNING: disable on close failed: {e}", file=sys.stderr, flush=True)
                sent = False
            self.ctrl.close()
            self.ctrl = None
        if self._counter is not None:
            self._counter.close()
        self.enabled = False
        return sent


class FakeBus:
    """An ideal arm: an enabled motor with kp > 0 reaches its MIT target by the next poll."""

    def __init__(self, hw, start_joints, stuck=(), silent=()):
        self.hw = hw
        self.cfg = {m.joint: m for m in hw.motors}
        self.pos = {m.joint: m.to_motor(q) for m, q in zip(hw.motors, start_joints)}
        self.stuck, self.silent, self.frozen = set(stuck), set(silent), set()
        self.temps = {}  # joint -> MOS temperature (C); 30 when not set
        self.enabled = False
        self.enable_calls = self.disable_calls = 0
        self.commands = []  # (joint, pos, vel, kp, kd, tau)
        self._last: Dict[str, tuple] = {}
        self._tick = 0

    # bus interface
    def open(self):
        pass

    def set_mode_mit(self):
        pass

    def enable_all(self):
        self.enabled = True
        self.enable_calls += 1

    def disable_all(self):
        self.enabled = False
        self.disable_calls += 1

    def request_all(self):
        pass

    def poll(self):
        self._tick += 1
        if not self.enabled:
            return
        for joint, (pos, _vel, kp, _kd, _tau) in self._last.items():
            if kp > 0 and joint not in self.stuck:
                self.pos[joint] = pos

    def state(self, joint):
        if joint in self.silent:
            return None
        return self.pos[joint], 0.0, self.temps.get(joint, 30.0), joint not in self.frozen

    def send_mit(self, joint, pos, vel, kp, kd, tau):
        self.commands.append((joint, pos, vel, kp, kd, tau))
        self._last[joint] = (pos, vel, kp, kd, tau)

    def close(self, disable=True):
        if disable:
            self.disable_all()
        return True

    # test helpers
    def freeze(self, joint):
        self.frozen.add(joint)

    def move_by_hand(self, joint, q):
        self.pos[joint] = self.cfg[joint].to_motor(q)

    def motor_pos(self, joint):
        return self.pos[joint]

    def last_command_joints(self):
        return [self.cfg[j].to_joint(self._last[j][0]) for j in self.hw.joints]

    def last_kp(self, joint):
        return self._last[joint][2]

    def last_kd(self, joint):
        return self._last[joint][3]
