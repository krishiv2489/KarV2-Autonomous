"""Regression fixtures intentionally spell out the external wheel contract."""
from pathlib import Path

import pytest
import yaml

from karv2_base.config_loader import ProfileValidationError, load_and_validate_robot_profile
from karv2_base.wheels import WHEEL_ORDER, WHEEL_JOINT_NAMES, WHEEL_MASKS

PROFILE = Path(__file__).resolve().parents[4] / "config/robot_profile.yaml"


def test_wire_layout():
    assert WHEEL_ORDER == ("FL", "FR", "RL", "RR")
    assert WHEEL_MASKS == {"FL": 1, "FR": 2, "RL": 4, "RR": 8, "ALL": 15}
    assert WHEEL_JOINT_NAMES == ("front_left_wheel_joint", "front_right_wheel_joint",
                                 "rear_left_wheel_joint", "rear_right_wheel_joint")


@pytest.mark.parametrize("fault", ["swap", "invalid_bit"])
def test_reject_misconfigured_wheels(tmp_path, fault):
    raw = yaml.safe_load(PROFILE.read_text())
    if fault == "swap":
        raw["wheels"]["order"] = ["FR", "FL", "RL", "RR"]
    else:
        raw["wheels"]["motor_invert"].update(max=2, value=[0, 2, 0, 1])
    path = tmp_path / "invalid.yaml"
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ProfileValidationError):
        load_and_validate_robot_profile(path)
