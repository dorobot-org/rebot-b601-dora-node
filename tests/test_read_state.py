"""tools/read_state.py (bring-up step P1) against the stand-in motorbridge: reads, never moves."""

from conftest import hw_variant
from test_motorbridge_bus import MOVES, stub  # noqa: F401  (stub is a fixture)

import pytest

from tools.read_state import main, run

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
