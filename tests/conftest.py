"""Shared paths. The vendor checkout (URDF and meshes) is not copied into this repository: set
REBOT_VENDOR to a reBotArm_control_py checkout; tests that need it are skipped without it."""

import os
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]
ARM = REPO / "arms" / "b601_rs.arm.yaml"
VENDOR = Path(os.environ.get("REBOT_VENDOR", REPO.parent / "reBotArm_control_py"))
URDF = VENDOR / "urdf" / "00-arm-rs_asm-v3" / "urdf" / "00-arm-rs_asm-v3.urdf"

needs_vendor = pytest.mark.skipif(not URDF.is_file(), reason=f"no vendor URDF at {URDF} (set REBOT_VENDOR)")


def hw_variant(directions=None, offsets=None):
    """The repository's hardware config with other directions / offsets (to test the motor -> joint mapping)."""
    from dataclasses import replace

    from b601_rs_node.hwconfig import load_hw_config

    hw = load_hw_config(REPO / "config" / "b601_rs.hw.yaml")
    motors = tuple(
        replace(m, direction=(directions or [m.direction] * 6)[i], offset=(offsets or [m.offset] * 6)[i])
        for i, m in enumerate(hw.motors)
    )
    return replace(hw, motors=motors)


class FakeClock:
    """A monotonic clock for tests: ``clock()`` reads it, ``clock.sleep(s)`` advances it."""

    def __init__(self, t: float = 0.0):
        self.t = t

    def __call__(self) -> float:
        return self.t

    def sleep(self, s: float) -> None:
        self.t += s
