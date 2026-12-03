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
    """Enough of MoveGroup for the probe: a go(wait=False) moves the arm 0.01 rad per poll until stopped.

    ``_gate_status`` as arm_gate builds it: ``latch_reason`` is the reason of the gate's last estop request (an
    estop request overwrites it), ``adapter.estop.reason`` the adapter's first latch reason (an estop while latched
    keeps it), ``adapter.fault`` the adapter's fault (a hardware fault latches with the fault as its reason)."""

    def __init__(self, move_while_estopped=False, on_estop=None):
        self.q = np.zeros(6)
        self.goal = None
        self.moving = False
        self.latched = False
        self.move_while_estopped = move_while_estopped
        self.on_estop = on_estop  # called after the probe's estop (e.g. a hardware fault during it)
        self._gate_status = {"latched": False, "latch_reason": None, "adapter": {"estop": None, "fault": None}}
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

    def _latch(self, reason, fault=None):
        self.latched = True
        st = self._gate_status
        st["latched"], st["latch_reason"] = True, reason
        if st["adapter"]["estop"] is None:
            st["adapter"]["estop"] = {"reason": reason, "state": "confirmed"}
        if fault is not None:
            st["adapter"]["fault"] = fault

    def hardware_fault(self, fault):
        """The adapter latches on a hardware fault (damps); the gate follows with the fault as its reason."""
        self._latch(fault, fault=fault)

    def estop(self, reason):
        self.calls.append(("estop", reason))
        self._latch(reason)
        if self.on_estop is not None:
            self.on_estop(self)

    def release(self):
        self.calls.append(("release",))
        self.latched = False
        self._gate_status = {"latched": False, "latch_reason": None, "adapter": {"estop": None, "fault": None}}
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


@pytest.mark.parametrize("when", ["before_the_probe", "before_the_estop", "while_estopped"])
def test_probe_never_releases_a_hardware_fault_latch(when):
    # final review I2: the probe's release must clear only its own estop, never a latch from a hardware fault
    # (tracking_error, link_lost, ...): that one is the operator's to release, the arm damps until then
    from apps.joint_moves import probe_ok, stop_probe

    fault = "tracking_error:joint2"
    group = FakeGroup()
    if when == "before_the_probe":
        group.hardware_fault(fault)
    elif when == "before_the_estop":  # the fault latches mid-stop; the probe's estop then overwrites the gate's reason
        real_stop = group.stop

        def stop():
            group.hardware_fault(fault)
            return real_stop()

        group.stop = stop
    else:
        group.on_estop = lambda g: g._gate_status["adapter"].update(fault="link_lost")
    result = stop_probe(group, [0.4, 0.4, 0.5, 0.0, 0.0, 0.0])
    assert ("release",) not in group.calls
    assert result["release"] is False and result["go_after_release"] is False
    assert result["aborted"] and not probe_ok(result)
    assert group.latched  # left latched
    if when == "before_the_probe":
        assert group.calls == []  # nothing moved, no estop sent
        assert fault in result["aborted"]
    elif when == "before_the_estop":
        assert fault in result["aborted"]
    else:
        assert "link_lost" in result["aborted"]
    gos_after_estop = group.calls[[c[0] for c in group.calls].index("estop") + 1:] if when != "before_the_probe" else []
    assert [c[0] for c in gos_after_estop] in (["go"], [])  # only the go that must fail while estopped


def test_probe_release_requires_its_own_estop():
    from apps.joint_moves import release_blocker

    own = {"latched": True, "latch_reason": "app_probe",
           "adapter": {"estop": {"reason": "app_probe", "state": "confirmed"}, "fault": None}}
    assert release_blocker(own) is None
    assert release_blocker(None) is not None
    assert release_blocker({**own, "latched": False}) is not None
    assert "op" in release_blocker({**own, "latch_reason": "op"})
    assert "over_temperature:joint3" in release_blocker(
        {**own, "adapter": {"estop": {"reason": "over_temperature:joint3", "state": "confirmed"},
                            "fault": "over_temperature:joint3"}})
    assert "link_lost" in release_blocker({**own, "adapter": {**own["adapter"], "fault": "link_lost"}})
    assert release_blocker({**own, "adapter": None}) is not None


def test_probe_runs_only_after_five_reached_moves_and_no_latch():
    from apps.joint_moves import probe_blocker

    free = {"latched": False, "latch_reason": None, "adapter": {"estop": None, "fault": None}}
    five = [("home", True, 0.0), ("a", True, 0.01), ("b", True, 0.01), ("c", True, 0.01), ("home", True, 0.0)]
    assert probe_blocker(five, free) is None
    assert "b" in probe_blocker(five[:2] + [("b", False, 0.3)] + five[3:], free)
    assert probe_blocker(five[:4], free) is not None  # not all five
    assert "tracking_error:joint2" in probe_blocker(
        five, {"latched": True, "latch_reason": "tracking_error:joint2", "adapter": None})
    assert probe_blocker(five, None) is not None
