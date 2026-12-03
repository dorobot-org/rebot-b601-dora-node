"""apps/joint_moves.py: a target counts as reached only if the arm is measured there."""

import numpy as np
import pytest

from apps.joint_moves import ARRIVAL_TOLERANCE, arrival


def test_reached_needs_the_measured_position():
    goal = np.array([0.04, 0.04, 0.05, 0.0, 0.0, 0.0])
    # P3 (2026-12-02): the executor reported every trajectory complete while the arm held still
    reached, err = arrival(True, np.zeros(6), goal)
    assert not reached and err == pytest.approx(0.05)
    reached, err = arrival(True, goal + 0.01, goal)
    assert reached and ARRIVAL_TOLERANCE == pytest.approx(0.02)


def test_failed_go_is_not_reached_even_when_there():
    goal = np.zeros(6)
    assert arrival(False, goal, goal)[0] is False


def test_tolerance_from_the_environment():
    from apps.joint_moves import tolerance

    assert tolerance({}) == pytest.approx(ARRIVAL_TOLERANCE)
    assert tolerance({"APP_ARRIVAL_TOLERANCE": "0.04"}) == pytest.approx(0.04)
    goal = np.zeros(6)
    assert arrival(True, goal + 0.03, goal, tol=0.04)[0] is True
    assert arrival(True, goal + 0.03, goal)[0] is False


def test_move_group_is_the_description_chain():
    # MoveGroup silently falls back to the first chain for an unknown group name: use the real one
    from apps.joint_moves import chain_name
    from conftest import ARM

    assert chain_name({"ROBOT_DESCRIPTION": str(ARM)}) == "main"


class FakeGroup:
    """Enough of MoveGroup for the probe: a go(wait=False) moves the arm 0.01 rad per poll until stopped."""

    def __init__(self, move_while_estopped=False):
        self.q = np.zeros(6)
        self.goal = None
        self.moving = False
        self.latched = False
        self.move_while_estopped = move_while_estopped
        self._gate_status = {"latched": False}
        self.calls = []

    def get_current_joint_values(self):
        return self.q.tolist()

    def _poll_until(self, cond, timeout):
        for _ in range(int(timeout / 0.05) + 1):
            if self.moving and (not self.latched or self.move_while_estopped):
                self.q = self.q + np.clip(self.goal - self.q, -0.01, 0.01)
            if cond():
                return True
        return cond()

    def go(self, goal, wait=True, timeout=30.0):
        self.calls.append(("go", wait))
        self.goal, self.moving = np.array(goal, dtype=float), True
        if not wait:
            return True
        if self.latched:
            self._poll_until(lambda: False, 0.5)
            self.moving = False
            return False
        self.q = self.goal.copy()
        self.moving = False
        return True

    def stop(self):
        self.calls.append(("stop",))
        self.moving = False
        return True

    def estop(self, reason):
        self.calls.append(("estop", reason))
        self.latched = True
        self._gate_status = {"latched": True}

    def release(self):
        self.calls.append(("release",))
        self.latched = False
        self._gate_status = {"latched": False}
        return True


def test_probe_stop_estop_release():
    from apps.joint_moves import probe_ok, stop_probe

    group = FakeGroup()
    goal = [0.4, 0.4, 0.5, 0.0, 0.0, 0.0]
    result = stop_probe(group, goal)
    assert result["stop"] is True and result["go_while_estopped"] is False
    assert result["moved_while_estopped"] == pytest.approx(0.0)
    assert result["release"] is True and result["go_after_release"] is True
    assert 0.0 < result["moved_before_stop"] < 0.4  # stopped mid-motion
    assert probe_ok(result)
    assert [c[0] for c in group.calls] == ["go", "stop", "estop", "go", "release", "go"]
    assert group.calls[0] == ("go", False)


def test_probe_fails_when_the_arm_moves_while_estopped():
    from apps.joint_moves import probe_ok, stop_probe

    result = stop_probe(FakeGroup(move_while_estopped=True), [0.4, 0.4, 0.5, 0.0, 0.0, 0.0])
    assert result["moved_while_estopped"] > 0.005
    assert not probe_ok(result)


def test_probe_off_by_default():
    from apps.joint_moves import probe_enabled

    assert probe_enabled({}) is False and probe_enabled({"APP_PROBE": "0"}) is False
    assert probe_enabled({"APP_PROBE": "1"}) is True
