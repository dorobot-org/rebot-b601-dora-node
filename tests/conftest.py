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
