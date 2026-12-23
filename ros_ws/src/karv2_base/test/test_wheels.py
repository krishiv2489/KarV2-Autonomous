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


@pytest.mark.parametrize("v,w,signs", [
    (.021, 0, (1, 1, 1, 1)),
    (-.021, 0, (-1, -1, -1, -1)),
    (0, .14, (-1, 1, -1, 1)),
    (0, -.14, (1, -1, 1, -1)),
])
def test_logical_motion_and_odometry(v, w, signs):
    from karv2_base.kinematics import (
        DIR_FORWARD, DIR_REVERSE, SkidSteerOdometry, wheel_rpm_to_twist,
    )
    from karv2_base.motion_limits import resolve, duty_pair
    from karv2_base.wheels import by_side

    _, p = load_and_validate_robot_profile(PROFILE, simulated=True)
    duty = by_side(*duty_pair(v, w, p, 35))
    assert duty == tuple(s * 35 for s in signs)
    rpm = resolve(p.motion, v, w, 35, 12).rpm
    assert tuple(1 if r > 0 else -1 if r < 0 else 0 for r in rpm) == signs
    assert wheel_rpm_to_twist(rpm, wheel_diameter_m=.07,
                              effective_track_width_m=.3) == pytest.approx((v, w))
    odom = SkidSteerOdometry(.07, .3, (200,) * 4)
    samples = dict(boot_id=1, encoder_valid=(1,) * 4,
                   dir_estimate=tuple(DIR_FORWARD if s > 0 else DIR_REVERSE for s in signs))
    odom.update(**samples, mcu_stamp_us=1, encoder_count=(0,) * 4)
    out = odom.update(**samples, mcu_stamp_us=100001, encoder_count=(2,) * 4)
    assert out.available
    assert tuple(1 if a > 0 else -1 for a in out.wheel_angles_rad) == signs
    assert (out.vx_mps * v > 0 if v else out.vx_mps == 0)
    assert (out.vyaw_rad_s * w > 0 if w else out.vyaw_rad_s == 0)


def test_simulated_feedback_hides_unobservable_direction():
    import math
    from karv2_base.kinematics import (
        DIR_FORWARD, DIR_REVERSE, DIR_UNKNOWN, DIR_ZERO, simulated_feedback,
    )
    for target, actual in ((0, 3), (0, -3), (3, -1), (-3, 1)):
        direction, rpm = simulated_feedback(target, actual)
        assert direction == DIR_UNKNOWN and math.isnan(rpm)
    assert simulated_feedback(0, 0) == (DIR_ZERO, 0)
    assert simulated_feedback(3, 2) == (DIR_FORWARD, 2)
    assert simulated_feedback(-3, -2) == (DIR_REVERSE, -2)
