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
