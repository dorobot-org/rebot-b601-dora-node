"""tools/read_state.py (bring-up steps P1 and P9) against the stand-in motorbridge: reads, never moves."""

from conftest import ARM, hw_variant
from test_motorbridge_bus import MOVES, stub  # noqa: F401  (stub is a fixture)

import numpy as np
import pytest
from dora_moveit.description.arm import load_arm_description
from dora_moveit.description.legacy import to_robot_config
from dora_moveit.ik_solver.advanced_ik_solver import ForwardKinematics

from tools.read_state import main, run, tool_point

HW = hw_variant(directions=[1, 1, -1, -1, -1, 1])  # mixed signs, so the mapping shows in the output
GRIPPER_ID = HW.gripper.can_id


def test_reads_only_by_disable_and_reports_ranges(stub):  # noqa: F811
    log, _ = stub
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=3, period=0.0, out=lines.append)
    assert not ({e[0] for e in log} & MOVES)
    assert summary["joint1"]["answered"] == 3
    # stub motor N sits at 0.1*N rad (motor side); joint3 has direction -1 in the hardware config
    assert summary["joint3"]["min"] == summary["joint3"]["max"] == pytest.approx(-0.3)
    assert summary["joint3"]["repeats"] == 2
    assert any("joint3" in line for line in lines)
    assert log[-1] == ("close",)


def test_silent_motor_reported(stub):  # noqa: F811
    log, silent = stub
    silent.add(5)
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=2, period=0.0, out=lines.append)
    assert summary["joint5"]["answered"] == 0
    assert any("joint5" in line and "NO ANSWER" in line for line in lines)


def test_outside_limits_flagged(stub):  # noqa: F811
    # mapped joints: 0.1, 0.2, -0.3, -0.4, -0.5, 0.6 (directions 1, 1, -1, -1, -1, 1)
    lines = []
    run(HW, [-1.0] * 6, [0.25] * 6, cycles=1, period=0.0, out=lines.append)
    rows = {line.split()[0]: line for line in lines if " id 0x" in line}
    assert "OUT OF LIMITS" in rows["joint6"]
    assert "OUT OF LIMITS" not in rows["joint3"]


def test_gripper_row_read_with_motors_off(stub):  # noqa: F811
    # P9 calibration: motor 7 is read like the joints, by a disable frame only (never enable, mode or MIT)
    log, _ = stub
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=2, period=0.0, out=lines.append, gripper=True)
    assert not ({e[0] for e in log} & MOVES)
    assert {e[0] for e in log if len(e) > 1 and e[1] == GRIPPER_ID} == {"disable"}
    assert sum(1 for e in log if e == ("disable", GRIPPER_ID)) == 2  # once per read
    assert log[-1] == ("close",)
    # stub motor 7 sits at 0.7 motor rad; the config's open_pos 0.785, closed_pos 0.0 make that opening 0.8917
    opening = (0.7 - HW.gripper.closed_pos) / (HW.gripper.open_pos - HW.gripper.closed_pos)
    rows = [line for line in lines if line.startswith("gripper ")]
    assert len(rows) == 3  # two reads and the summary
    assert all("+0.7000" in row for row in rows)
    assert all(f"{opening:+.4f}" in row for row in rows)
    assert "id 0x07" in rows[0] and "opening" in rows[0]
    assert "answered 2/2" in rows[-1]
    g = summary["gripper"]
    assert g["motor_min"] == g["motor_max"] == pytest.approx(0.7)
    assert g["min"] == g["max"] == pytest.approx(opening)
    assert g["answered"] == 2 and g["repeats"] == 1
    assert summary["joint3"]["answered"] == 2  # the joints are read as before


def test_gripper_not_read_without_the_flag(stub):  # noqa: F811
    log, _ = stub
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=1, period=0.0, out=lines.append)
    assert GRIPPER_ID not in {e[1] for e in log if len(e) > 1}
    assert "gripper" not in summary
    assert not any(line.startswith("gripper ") for line in lines)


def test_silent_gripper_reported(stub):  # noqa: F811
    log, silent = stub
    silent.add(GRIPPER_ID)
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=2, period=0.0, out=lines.append, gripper=True)
    assert summary["gripper"]["answered"] == 0
    assert any(line.startswith("gripper ") and "NO ANSWER" in line for line in lines)
    assert any(line.startswith("gripper ") and "never answered" in line for line in lines)


def test_gripper_flag_on_the_command_line(stub, capsys):  # noqa: F811
    log, _ = stub
    main(["--gripper", "--seconds", "0.1", "--rate", "10"])  # one read
    out = capsys.readouterr().out
    assert any(line.startswith("gripper id 0x07") for line in out.splitlines())
    assert ("disable", GRIPPER_ID) in log
    assert not ({e[0] for e in log} & MOVES)


# --fk (P9, the workspace floor): the tool point by dora-moveit's forward kinematics of the joints read

STUB_JOINTS = [0.1, 0.2, -0.3, -0.4, -0.5, 0.6]  # HW's mapping of the stub's motor positions (directions above)


def test_fk_prints_the_tool_point_of_each_read(stub):  # noqa: F811
    log, _ = stub
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=2, period=0.0, out=lines.append, tool=tool_point(ARM, HW))
    assert not ({e[0] for e in log} & MOVES)
    x, y, z = ForwardKinematics(to_robot_config(load_arm_description(ARM))).compute_fk(np.array(STUB_JOINTS))[0]
    rows = [line for line in lines if line.startswith("tool ")]
    assert len(rows) == 3  # two reads and the summary
    assert all(f"x {x:+.4f}  y {y:+.4f}  z {z:+.4f} m" in row for row in rows[:2])
    assert f"z [{z:+.4f}, {z:+.4f}] m" in rows[-1] and "2/2 reads" in rows[-1]
    assert summary["tool"]["z"] == pytest.approx((z, z))
    assert summary["tool"]["x"] == pytest.approx((x, x)) and summary["tool"]["y"] == pytest.approx((y, y))
    assert summary["tool"]["points"] == 2
    assert summary["joint3"]["answered"] == 2  # the joints are read and printed as before
    assert any(line.startswith("joint3 ") for line in lines)


def test_fk_of_home_is_the_description_tool_point(stub):  # noqa: F811
    # offsets cancel the stub's 0.1*N motor rad: every joint reads 0 (home); the README's home tool point is
    # about 0.30 m forward and 0.218 m up in the base frame
    hw = hw_variant(directions=[1] * 6, offsets=[-0.1 * (i + 1) for i in range(6)])
    lines = []
    run(hw, [-1.0] * 6, [1.0] * 6, cycles=1, period=0.0, out=lines.append, tool=tool_point(ARM, hw))
    row = next(line for line in lines if line.startswith("tool "))
    assert "x +0.3017  y +0.0000  z +0.2177 m" in row


def test_fk_needs_every_joint(stub):  # noqa: F811
    log, silent = stub
    silent.add(5)
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=2, period=0.0, out=lines.append, tool=tool_point(ARM, HW))
    rows = [line for line in lines if line.startswith("tool ")]
    assert rows[0].startswith("tool  no FK") and "joint5" in rows[0]
    assert "never computed" in rows[-1]
    assert summary["tool"]["points"] == 0


def test_tool_point_refuses_another_joint_order():
    from dataclasses import replace

    swapped = replace(HW, motors=(HW.motors[1], HW.motors[0]) + HW.motors[2:])
    with pytest.raises(ValueError, match="joint order"):
        tool_point(ARM, swapped)


def test_no_tool_row_without_the_flag(stub):  # noqa: F811
    lines = []
    summary = run(HW, [-1.0] * 6, [1.0] * 6, cycles=1, period=0.0, out=lines.append)
    assert "tool" not in summary
    assert not any(line.startswith("tool ") for line in lines)


def test_fk_flag_on_the_command_line(stub, capsys):  # noqa: F811
    log, _ = stub
    main(["--fk", "--gripper", "--seconds", "0.1", "--rate", "10"])  # one read, the repository's config
    out = capsys.readouterr().out.splitlines()
    assert sum(1 for line in out if line.startswith(("tool  x +", "tool  x -"))) == 1  # the one read
    assert sum(1 for line in out if line.startswith("tool  x [")) == 1  # the summary
    assert any(line.startswith("gripper id 0x07") for line in out)
    assert not ({e[0] for e in log} & MOVES)
