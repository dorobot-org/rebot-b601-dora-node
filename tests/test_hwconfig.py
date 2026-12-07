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


def test_repository_config_has_an_uncalibrated_gripper():
    g = load_hw_config(CONFIG).gripper
    assert (g.can_id, g.feedback_id, g.model) == (0x07, 0xFD, "rs-00")
    assert g.calibrated is False, "bring-up P9 sets calibrated: true on purpose: update this test in that commit"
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
