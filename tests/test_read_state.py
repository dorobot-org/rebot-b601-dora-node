"""tools/read_state.py (bring-up step P1) against the stand-in motorbridge: reads, never moves."""

from conftest import hw_variant
from test_motorbridge_bus import MOVES, stub  # noqa: F401  (stub is a fixture)

import pytest

from tools.read_state import run

HW = hw_variant(directions=[1, 1, -1, -1, -1, 1])  # mixed signs, so the mapping shows in the output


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
