"""apps/print_state.py (bring-up P5): one line per arm_joint_state / arm_status pair."""

from dora_moveit.controller.messages import ArmStatus, ChainState, JointState

from apps.print_state import line

NAMES = ("joint1", "joint2", "joint3", "joint4", "joint5", "joint6")


def test_line_has_every_joint_and_whether_enabled():
    state = JointState(1.0, {"main": ChainState(NAMES, (0.0, -0.022, -0.0215, 0.001, 0.0, 0.0), None)})
    status = ArmStatus(stamp=1.0, contract="1.0", mode="setpoint", timing=None, enabled=False, estop=None,
                       stop=None, release=None, execution=None, fault=None)
    text = line(state, status)
    assert "joint2=-0.0220" in text and "joint3=-0.0215" in text and "joint6=+0.0000" in text
    assert "enabled=False" in text and "fault=None" in text


def test_line_before_any_status():
    state = JointState(1.0, {"main": ChainState(NAMES, (0.0,) * 6, None)})
    assert "status: none yet" in line(state, None)
