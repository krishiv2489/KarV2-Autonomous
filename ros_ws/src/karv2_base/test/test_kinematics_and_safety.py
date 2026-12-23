"""Unit tests for KarV2 config schema, kinematics, odometry, IMU, and safety gate."""

from __future__ import annotations

import copy
import math
from pathlib import Path

import pytest

from karv2_base.config_loader import (
    ProfileValidationError,
    diff_profiles,
    load_and_validate_robot_profile,
    save_robot_profile_with_backup,
    validate_mission_profile,
)
from karv2_base.kinematics import (
    DIR_FORWARD,
    DIR_REVERSE,
    DIR_UNKNOWN,
    DIR_ZERO,
    GATE_REASON_CALIBRATION_INCOMPLETE,
    GATE_REASON_DISARMED,
    GATE_REASON_MCU_OFFLINE,
    GATE_REASON_OK,
    GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN,
    GATE_REASON_SCAN_STALE,
    GATE_REASON_TILT_EXCEEDED,
    INHIBIT_RELEASED_RUN,
    MonotonicMcuClock,
    SkidSteerOdometry,
    evaluate_supervisor_gate,
    process_imu_raw,
    twist_to_wheel_rpm,
)

REPO_ROOT = Path(__file__).resolve().parents[4]


def test_canonical_robot_and_draft_mission_profiles() -> None:
    robot_yaml = REPO_ROOT / "config" / "robot_profile.yaml"
    raw, summary = load_and_validate_robot_profile(robot_yaml)
    assert summary.revision >= 1
    assert summary.ppr_calibrated is False
    assert summary.watchdog_ms <= 300
    assert summary.reversal_deadtime_ms >= 80
    assert "wheels.encoder_ppr" in summary.provisional_fields

    # Out-of-bounds watchdog rejected
    bad = copy.deepcopy(raw)
    bad["mcu"]["watchdog_ms"]["value"] = 500
    tmp_bad = REPO_ROOT / "artifacts" / "_test_bad_robot.yaml"
    tmp_bad.parent.mkdir(parents=True, exist_ok=True)
    import yaml
    tmp_bad.write_text(yaml.safe_dump(bad), encoding="utf-8")
    try:
        with pytest.raises(ProfileValidationError):
            load_and_validate_robot_profile(tmp_bad)
    finally:
        tmp_bad.unlink(missing_ok=True)

    # Staged diff & backup/save on temp copy
    copy_path = REPO_ROOT / "artifacts" / "_test_copy_robot.yaml"
    copy_path.write_text(robot_yaml.read_text(encoding="utf-8"), encoding="utf-8")
    try:
        edited = copy.deepcopy(raw)
        edited["wheels"]["encoder_ppr"]["value"] = [200.0, 200.0, 200.0, 200.0]
        diffs = diff_profiles(raw, edited)
        assert any(p == "wheels.encoder_ppr.value" for p, _, _ in diffs)
        bkp = save_robot_profile_with_backup(copy_path, edited, backup_dir=REPO_ROOT / "artifacts" / "_test_bkp")
        assert bkp.is_file()
        _, sum2 = load_and_validate_robot_profile(copy_path)
        assert sum2.ppr_calibrated is True
    finally:
        copy_path.unlink(missing_ok=True)
        for f in (REPO_ROOT / "artifacts" / "_test_bkp").glob("*"):
            f.unlink(missing_ok=True)
        (REPO_ROOT / "artifacts" / "_test_bkp").rmdir()

    # Draft mission profile MUST fail live approval validation
    mission_yaml = REPO_ROOT / "config" / "mission_igvc_draft.yaml"
    _, issues = validate_mission_profile(mission_yaml, require_approved_for_live=True)
    assert any("approved is false" in i for i in issues)
    assert any("dwell_nav_stop_s" in i for i in issues)


def test_differential_kinematics_curvature_scaling() -> None:
    # Straight forward: 0.2 m/s with 0.070 m wheel -> ~54.567 RPM
    rpms = twist_to_wheel_rpm(0.2, 0.0, wheel_diameter_m=0.070, effective_track_width_m=0.300, max_rpm=90.0)
    expected = (60.0 * 0.2) / (math.pi * 0.070)
    assert rpms == pytest.approx((expected, expected, expected, expected), rel=1e-6)

    # High command preserves L/R ratio under saturation
    scaled = twist_to_wheel_rpm(1.0, 2.0, wheel_diameter_m=0.070, effective_track_width_m=0.300, max_rpm=60.0)
    assert max(abs(x) for x in scaled) == pytest.approx(60.0, abs=1e-6)
    assert scaled[1] > scaled[0]


def test_skid_steer_odometry_truthfulness_and_slip() -> None:
    # Uncalibrated PPR blocks odom
    uncal = SkidSteerOdometry(0.070, 0.300, (0.0, 200.0, 200.0, 200.0))
    assert not uncal.update(
        boot_id=1, mcu_stamp_us=1000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_ZERO, DIR_ZERO, DIR_ZERO, DIR_ZERO), encoder_count=(0, 0, 0, 0),
    ).available

    odom = SkidSteerOdometry(0.070, 0.300, (200.0, 200.0, 200.0, 200.0))
    r0 = odom.update(
        boot_id=1, mcu_stamp_us=1_000_000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_ZERO, DIR_ZERO, DIR_ZERO, DIR_ZERO), encoder_count=(0, 0, 0, 0),
    )
    assert r0.available and r0.reason == "baseline_initialized"

    # Low-speed reverse motion must use the MCU direction estimate to sign
    # monotonically increasing single-channel counts; it must not become a
    # false forward displacement merely because the count delta is positive.
    reverse_odom = SkidSteerOdometry(0.070, 0.300, (200.0, 200.0, 200.0, 200.0))
    reverse_odom.update(
        boot_id=1, mcu_stamp_us=1_000_000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_ZERO, DIR_ZERO, DIR_ZERO, DIR_ZERO), encoder_count=(0, 0, 0, 0),
    )
    r_reverse = reverse_odom.update(
        boot_id=1, mcu_stamp_us=1_100_000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_REVERSE, DIR_REVERSE, DIR_REVERSE, DIR_REVERSE),
        encoder_count=(2, 2, 2, 2), imu_gz_rad_s=0.0,
    )
    assert r_reverse.available
    assert r_reverse.x_m == pytest.approx(-(2.0 / 200.0) * math.pi * 0.070, abs=1e-9)

    # Unknown direction with non-zero counts refuses displacement
    r_unk = odom.update(
        boot_id=1, mcu_stamp_us=1_100_000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_UNKNOWN, DIR_FORWARD, DIR_FORWARD, DIR_FORWARD), encoder_count=(10, 10, 10, 10),
    )
    assert not r_unk.available and r_unk.reason.startswith("unknown_direction")

    # 1 full rev forward over 1.0 s -> dx = pi * 0.070
    r1 = odom.update(
        boot_id=1, mcu_stamp_us=2_100_000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_FORWARD, DIR_FORWARD, DIR_FORWARD, DIR_FORWARD),
        encoder_count=(210, 210, 210, 210), imu_gz_rad_s=0.0,
    )
    assert r1.available and r1.x_m == pytest.approx(math.pi * 0.070, abs=1e-6)
    assert not r1.slip_detected

    # Severe front/rear wheel disagreement triggers slip flag and covariance inflation
    r_slip = odom.update(
        boot_id=1, mcu_stamp_us=2_200_000, encoder_valid=(1, 1, 1, 1),
        dir_estimate=(DIR_FORWARD, DIR_FORWARD, DIR_FORWARD, DIR_FORWARD),
        encoder_count=(260, 210, 210, 210), imu_gz_rad_s=0.0,
    )
    assert r_slip.available and r_slip.slip_detected
    assert r_slip.pose_covariance[0] > r1.pose_covariance[0] * 3.0


def test_imu_clock_and_supervisor_gate() -> None:
    clk = MonotonicMcuClock()
    t1 = clk.stamp_ns(1, 1000, 10_000_000)
    t2 = clk.stamp_ns(1, 2000, 10_000_000)
    t3 = clk.stamp_ns(2, 500, 10_500_000)  # reboot!
    assert t1 is not None and t2 is not None and t3 is not None
    assert t1 < t2 < t3

    imu_ok = process_imu_raw(
        valid=True, accel_m_s2=(0.0, 0.0, 9.81), gyro_rad_s=(0.0, 0.0, 0.1),
        gyro_bias_rad_s=(0.0, 0.0, 0.01), accel_bias_m_s2=(0.0, 0.0, 0.0),
        gyro_variance=0.002, accel_variance=0.04, max_tilt_roll_deg=18.0, max_tilt_pitch_deg=20.0,
    )
    assert imu_ok.available and imu_ok.tilt_ok
    assert imu_ok.orientation_covariance[0] == -1.0
    assert imu_ok.angular_velocity[2] == pytest.approx(0.09, abs=1e-6)

    imu_tilt = process_imu_raw(
        valid=True, accel_m_s2=(0.0, 6.0, 7.0), gyro_rad_s=(0.0, 0.0, 0.0),
        gyro_bias_rad_s=(0.0, 0.0, 0.0), accel_bias_m_s2=(0.0, 0.0, 0.0),
        gyro_variance=0.002, accel_variance=0.04, max_tilt_roll_deg=18.0, max_tilt_pitch_deg=20.0,
    )
    assert imu_tilt.available and not imu_tilt.tilt_ok

    # Upside-down mounted IMU (roll=pi): accel z=-9.81 in imu_link becomes +9.81 in base_link, wz flips sign!
    imu_upside_down = process_imu_raw(
        valid=True, accel_m_s2=(0.0, 0.0, -9.81), gyro_rad_s=(0.0, 0.0, -0.5),
        gyro_bias_rad_s=(0.0, 0.0, 0.0), accel_bias_m_s2=(0.0, 0.0, 0.0),
        gyro_variance=0.002, accel_variance=0.04, max_tilt_roll_deg=18.0, max_tilt_pitch_deg=20.0,
        imu_rpy_rad=(math.pi, 0.0, 0.0),
    )
    assert imu_upside_down.available and imu_upside_down.tilt_ok
    assert imu_upside_down.base_wz_rad_s == pytest.approx(0.5, abs=1e-6)
    assert imu_upside_down.angular_velocity[2] == pytest.approx(-0.5, abs=1e-6)

    g_off = evaluate_supervisor_gate(
        armed=True, autonomy_mode=True, mcu_connected=False, mcu_ready=True, mcu_fault_flags=0,
        mcu_stop_latched=False, calibration_valid=True, odom_fresh=True, imu_fresh=True,
        scan_fresh=True, tf_ready=True, tilt_ok=True, slip_ok=True, cmd_fresh=True,
        require_scan=True, require_tf=True,
        physical_inhibit=INHIBIT_RELEASED_RUN,
    )
    assert not g_off.allowed and g_off.gate_reason == GATE_REASON_MCU_OFFLINE and g_off.must_stop

    g_scan = evaluate_supervisor_gate(
        armed=True, autonomy_mode=True, mcu_connected=True, mcu_ready=True, mcu_fault_flags=0,
        mcu_stop_latched=False, calibration_valid=True, odom_fresh=True, imu_fresh=True,
        scan_fresh=False, tf_ready=True, tilt_ok=True, slip_ok=True, cmd_fresh=True,
        require_scan=True, require_tf=True,
        physical_inhibit=INHIBIT_RELEASED_RUN,
    )
    assert not g_scan.allowed and g_scan.gate_reason == GATE_REASON_SCAN_STALE and g_scan.must_stop

    g_ok = evaluate_supervisor_gate(
        armed=True, autonomy_mode=True, mcu_connected=True, mcu_ready=True, mcu_fault_flags=0,
        mcu_stop_latched=False, calibration_valid=True, odom_fresh=True, imu_fresh=True,
        scan_fresh=True, tf_ready=True, tilt_ok=True, slip_ok=True, cmd_fresh=True,
        require_scan=True, require_tf=True,
        physical_inhibit=INHIBIT_RELEASED_RUN,
    )
    assert g_ok.allowed and g_ok.gate_reason == GATE_REASON_OK

    g_inhibit = evaluate_supervisor_gate(
        armed=True, autonomy_mode=True, mcu_connected=True, mcu_ready=True, mcu_fault_flags=0,
        mcu_stop_latched=False, calibration_valid=True, odom_fresh=True, imu_fresh=True,
        scan_fresh=True, tf_ready=True, tilt_ok=True, slip_ok=True, cmd_fresh=True,
        require_scan=True, require_tf=True,
    )
    assert not g_inhibit.allowed
    assert g_inhibit.gate_reason == GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN
    assert g_inhibit.must_stop

    # The same independent cutoff is required for live supervised manual
    # authority.  UNKNOWN must not be converted into a released state merely
    # because the command came from a browser or a joystick instead of Nav2.
    g_manual_unknown = evaluate_supervisor_gate(
        armed=True, autonomy_mode=False, mcu_connected=True, mcu_ready=True, mcu_fault_flags=0,
        mcu_stop_latched=False, calibration_valid=False, odom_fresh=False, imu_fresh=False,
        scan_fresh=False, tf_ready=False, tilt_ok=True, slip_ok=True, cmd_fresh=True,
        require_scan=True, require_tf=True,
    )
    assert not g_manual_unknown.allowed
    assert g_manual_unknown.gate_reason == GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN
    assert g_manual_unknown.must_stop

@pytest.mark.parametrize("key,value", [
    ("watchdog_ms", 301), ("max_duty_pct", 36),
    ("reversal_deadtime_ms", 79), ("stall_timeout_ms", 601),
])
def test_editable_metadata_cannot_relax_motion_limits(tmp_path, key, value):
    import yaml
    raw, _ = load_and_validate_robot_profile(REPO_ROOT / "config" / "robot_profile.yaml")
    raw["mcu"][key].update(value=value, min=0, max=5000)
    path = tmp_path / "unsafe.yaml"
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ProfileValidationError, match=key):
        load_and_validate_robot_profile(path)


def test_arm_limits_use_stricter_profile_or_readback():
    from karv2_base.arm_policy import arm_limits

    caps = dict(mcu_duty=30, mcu_rpm=70.0, profile_duty=25, profile_rpm=75.0)
    assert arm_limits(0, 0, **caps) == (25, 70.0)
    assert arm_limits(20, 45, **caps) == (20, 45)
    for duty, rpm in ((26, 70), (-1, 0), (25, 71), (0, -1), (0, 0.5), (0, math.nan), (0, math.inf)):
        assert arm_limits(duty, rpm, **caps) is None
    assert arm_limits(35, 75, mcu_duty=35, mcu_rpm=75) == (35, 75)
    assert arm_limits(0, 0, mcu_duty=36, mcu_rpm=75) is None
    assert arm_limits(31, 0, mcu_duty=30, mcu_rpm=75) is None
    assert arm_limits(0, 0, mcu_duty=35, mcu_rpm=math.nan) is None
