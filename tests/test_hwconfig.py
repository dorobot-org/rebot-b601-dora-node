"""config/b601_rs.hw.yaml: the optional gripper section."""

from pathlib import Path

import pytest
import yaml

from b601_rs_node.hwconfig import load_hw_config

REPO = Path(__file__).resolve().parent.parent
CONFIG = REPO / "config" / "b601_rs.hw.yaml"


def _write(tmp_path, mutate):
    data = yaml.safe_load(CONFIG.read_text())
    mutate(data)
    path = tmp_path / "hw.yaml"
    path.write_text(yaml.safe_dump(data))
    return path


def test_repository_config_has_the_gripper_measured_at_p9():
    # bring-up P9 (2026-12-07) on the real B601-RS: calibrated by hand (P9.1), the gains tuned on that stroke
    # (P9.3). A change here is a new calibration or tuning on the arm: update this test in that commit
    g = load_hw_config(CONFIG).gripper
    assert (g.can_id, g.feedback_id, g.model) == (0x07, 0xFD, "rs-00")
    assert g.calibrated is True
    assert (g.open_pos, g.closed_pos) == (5.9112, -0.0169)
    assert (g.kp_min, g.kp_max, g.kd, g.default_effort, g.max_speed) == (0.8, 2.0, 0.2, 0.5, 0.8)
    assert (g.max_lead, g.squeeze) == (0.2, 0.05)
    stroke = g.open_pos - g.closed_pos
    assert stroke == pytest.approx(5.928, abs=1e-3)  # 7.55 times the 0.785 rad the Seeed plugin's range gave

    def kp(effort):
        return g.kp_min + (g.kp_max - g.kp_min) * effort

    # the force bounds, in Nm (kp x opening x stroke): moving at the default effort, held after blocked at it, and
    # moving at full effort, below the 3 Nm bound set at P9 for the RS-00
    assert kp(g.default_effort) * g.max_lead * stroke == pytest.approx(1.66, abs=0.005)
    assert kp(g.default_effort) * g.squeeze * stroke == pytest.approx(0.41, abs=0.01)
    assert kp(1.0) * g.max_lead * stroke == pytest.approx(2.37, abs=0.005) and kp(1.0) * g.max_lead * stroke < 3.0
    assert g.to_opening(g.open_pos) == pytest.approx(1.0) and g.to_opening(g.closed_pos) == pytest.approx(0.0)
    assert g.to_motor(g.to_opening(0.3)) == pytest.approx(0.3)


def test_no_gripper_section_is_none(tmp_path):
    path = _write(tmp_path, lambda d: d.pop("gripper"))
    assert load_hw_config(path).gripper is None


@pytest.mark.parametrize("change, match", [
    ({"open_pos": 0.0, "closed_pos": 0.0}, "open_pos"),          # no stroke
    ({"kp_min": 13.0}, "kp_min"),                                # kp_min > kp_max
    ({"default_effort": 1.5}, "default_effort"),
    ({"squeeze": 0.3}, "squeeze"),                               # needs 0 < squeeze < max_lead < max_tracking_error
    ({"can_id": 0x03}, "can_id"),                                # a joint's id
    ({"feedback_id": 0xFE}, "feedback_id"),                      # the joints answer to 0xFD
    ({"calibrated": "yes"}, "calibrated"),                       # must be a YAML boolean
    ({"extra": 1}, "keys"),
])
def test_bad_gripper_sections_are_refused(tmp_path, change, match):
    path = _write(tmp_path, lambda d: d["gripper"].update(change))
    with pytest.raises(ValueError, match=match):
        load_hw_config(path)


GRIPPER_FLOATS = ("open_pos", "closed_pos", "kp_min", "kp_max", "kd", "default_effort", "max_speed", "max_lead",
                  "squeeze", "reached_tol", "stall_eps", "stall_s", "max_tracking_error")


@pytest.mark.parametrize("value", [float("nan"), float("inf"), float("-inf")], ids=["nan", "inf", "-inf"])
@pytest.mark.parametrize("key", GRIPPER_FLOATS)
def test_non_finite_gripper_numbers_are_refused(tmp_path, key, value):
    # YAML .nan / .inf / -.inf: refused, the error names the key
    path = _write(tmp_path, lambda d: d["gripper"].update({key: value}))
    with pytest.raises(ValueError, match=rf"gripper\.{key} \S+ must be a finite number"):
        load_hw_config(path)
