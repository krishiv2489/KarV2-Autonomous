"""Offline B2 tests. Synthetic values never authorize physical operation."""
import math
from pathlib import Path
import pytest
import yaml

from karv2_base.config_loader import ProfileValidationError, load_and_validate_robot_profile
from karv2_base.motion_limits import resolve

PROFILE = Path(__file__).resolve().parents[4] / "config/robot_profile.yaml"


def synthetic():
    raw = yaml.safe_load(PROFILE.read_text())
    raw["wheels"]["encoder_ppr"]["value"] = [20] * 4
    raw["wheels"]["encoder_ppr"]["origin"] = "measured"
    raw["motion"]["loaded"] = dict(source="synthetic test fixture", duty_pct=35, **{
        direction: dict(min_rpm=[4] * 4, max_rpm=[14, 13, 13, 12], breakaway_duty_pct=[28] * 4)
        for direction in ("forward", "reverse")})
    return raw


def load(tmp_path, raw):
    path = tmp_path / "fixture.yaml"
    path.write_text(yaml.safe_dump(raw))
    return load_and_validate_robot_profile(path)[1].motion


def test_unknown_blocks_live_only():
    assert load_and_validate_robot_profile(PROFILE)[1].motion is None
    sim = load_and_validate_robot_profile(PROFILE, simulated=True)[1]
    assert sim.motion and sim.ppr_calibrated


@pytest.mark.parametrize("fault", ["old_caps", "duty", "rpm", "breakaway", "sparse", "weak",
                                   "reverse", "ppr", "reason", "unsupported", "missing", "provisional_ppr", "fractional_ppr"])
def test_reject_unsafe_profile(tmp_path, fault):
    raw = synthetic()
    loaded = raw["motion"]["loaded"]
    if fault == "old_caps":
        raw["safety"]["max_linear_vel_mps"]["value"] = 0.12
        raw["safety"]["max_angular_vel_rad_s"]["value"] = 0.70
    elif fault == "duty":
        raw["mcu"]["max_duty_pct"]["value"] = 29
    elif fault == "rpm":
        raw["mcu"]["max_rpm"]["value"] = 13
    elif fault == "breakaway":
        loaded["forward"]["breakaway_duty_pct"][3] = 36
    elif fault == "sparse":
        raw["mcu"]["stall_timeout_ms"]["value"] = 300
    elif fault == "weak":
        loaded["reverse"]["max_rpm"][2] = 11
    elif fault == "reverse":
        del loaded["reverse"]
    elif fault == "ppr":
        raw["wheels"]["encoder_ppr"]["value"][0] = 0
    elif fault == "provisional_ppr":
        raw["wheels"]["encoder_ppr"]["origin"] = "provisional"
    elif fault == "fractional_ppr":
        raw["wheels"]["encoder_ppr"]["value"][0] = 0.5
    elif fault == "reason":
        del raw["mcu"]["max_rpm"]["reason"]
    elif fault == "unsupported":
        loaded["duty_pct"] = 30
    else:
        del raw["motion"]
    with pytest.raises(ProfileValidationError):
        load(tmp_path, raw)


@pytest.mark.parametrize("v,w", [(0, 0), (.021, 0), (-.021, 0), (0, .14), (0, -.14),
                                 (.021, .14), (.021, -.14), (-.021, .14), (.21, 1.4)])
def test_common_scale_and_deliberate_stops(tmp_path, v, w):
    limits = load(tmp_path, synthetic())
    cmd = resolve(limits, v, w, 35, 12)
    assert 0 < cmd.scale <= 1
    assert cmd.v == pytest.approx(v * cmd.scale)
    assert cmd.w == pytest.approx(w * cmd.scale)
    for r in cmd.rpm:
        assert r == 0 or 60_000 / (590 * 20) <= abs(r) <= 12
    left, right, rear_left, rear_right = cmd.rpm
    assert (left, right) == (rear_left, rear_right)
    assert (left + right) * math.pi * .07 / 120 == pytest.approx(cmd.v)
    assert (right - left) * math.pi * .07 / 60 / .3 == pytest.approx(cmd.w)


def test_reject_instead_of_clipping_or_speeding_up(tmp_path):
    limits = load(tmp_path, synthetic())
    for args in [(.021, .13, 35, 12), (.001, 0, 35, 12), (.021, 0, 34, 12),
                 (.021, 0, 35, 5), (.12, .70, 35, 12), (math.nan, 0, 35, 12)]:
        with pytest.raises(ValueError):
            resolve(limits, *args)
    cmd = resolve(limits, .21, .01, 35, 12)
    assert cmd.scale == pytest.approx(.1)
    assert cmd.w == pytest.approx(.001)


def test_manual_fraction_and_session_admission():
    from karv2_base.motion_limits import duty_pair, supports_session
    profile = load_and_validate_robot_profile(PROFILE)[1]
    assert not supports_session(profile.motion, 35, 12)
    assert duty_pair(.021, 0, profile, 35) == (35, 35)
    assert duty_pair(0, .14, profile, 25) == (-25, 25)
    assert duty_pair(-.021, .14, profile, 25) == (-25, 0)
    sim = load_and_validate_robot_profile(PROFILE, simulated=True)[1]
    assert supports_session(sim.motion, 35, 12)
    assert not supports_session(sim.motion, 34, 12)
    assert not supports_session(sim.motion, 35, 13)
