"""tools/hold.py (bring-up step P2) on the fake bus: holds where the arm is, then damps, then disables."""

import numpy as np
import pytest

from b601_rs_node.bus import FakeBus
from b601_rs_node.controller import ArmController
from test_motorbridge_bus import HW
from tools.hold import run

LIM = ([-3.0] * 6, [3.0] * 6, [1.0] * 6)


def test_holds_then_damps_then_disables():
    bus = FakeBus(HW, start_joints=[0.1, 0.2, 0.3, 0.0, 0.0, 0.0])
    arm = ArmController(bus, HW, *LIM)
    lines = []
    report = run(arm, hold_s=0.2, damp_s=0.1, out=lines.append, sleep=lambda s: None)
    kps = {c[3] for c in bus.commands}
    assert kps & {m.kp for m in HW.motors} and 0.0 in kps  # hold frames, then damp frames
    assert bus.commands[-1][3] == 0.0  # the last frame was a damp frame
    assert bus.enabled is False
    assert report["hold_max_error"] == pytest.approx(0.0)
    assert np.allclose(report["start"], [0.1, 0.2, 0.3, 0.0, 0.0, 0.0])
    assert report["estop"] is True


def test_no_feedback_refuses_to_enable():
    bus = FakeBus(HW, start_joints=[0.0] * 6, silent={"joint2"})
    arm = ArmController(bus, HW, *LIM)
    with pytest.raises(RuntimeError, match="joint2"):
        run(arm, hold_s=0.1, damp_s=0.1, out=lambda s: None, sleep=lambda s: None)
    assert bus.enable_calls == 0
