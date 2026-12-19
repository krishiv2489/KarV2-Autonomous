"""Tests for calibration math, serial bandwidth budget, and offline CLI commands."""

from __future__ import annotations

import math
from pathlib import Path

import pytest
from rclpy.serialization import serialize_message

from karv2_interfaces.msg import ImuRaw, McuStatus, WheelCommand, WheelState
from karv2_interfaces.srv import McuConfig
from karv2_tools.calibration_math import (
    analyze_step_response,
    compute_braking_distance_m,
    compute_effective_track_from_rotation,
    compute_imu_calibration,
    compute_ppr_from_samples,
    compute_wheel_diameter_from_roll,
    estimate_serial_bandwidth,
)
from karv2_tools.cli import _config_matches_profile, main as cli_main

REPO_ROOT = Path(__file__).resolve().parents[4]


def test_calibration_math_ppr_imu_geometry_and_step() -> None:
    ppr_res = compute_ppr_from_samples([(100, 300, 1.0), (500, 904, 2.0)])
    assert ppr_res.acceptable is True
    assert ppr_res.mean_ppr == pytest.approx(201.0, abs=1e-6)

    with pytest.raises(ValueError):
        compute_ppr_from_samples([(0, 200, 1.0)])  # < 2 samples

    spread = compute_ppr_from_samples([(0, 200, 1.0), (0, 400, 1.0)])
    assert spread.acceptable is False
    assert spread.warning is not None

    gyros = [(0.01, -0.02, 0.005) for _ in range(25)]
    accels = [(0.0, 0.0, 9.81) for _ in range(25)]
    imu_res = compute_imu_calibration(gyros, accels)
    assert imu_res.z_up_aligned is True
    assert imu_res.gyro_bias_rad_s[2] == pytest.approx(0.005, abs=1e-6)

    d_eff = compute_wheel_diameter_from_roll(2.0, [1819, 1819, 1819, 1819], [200.0] * 4)
    assert d_eff == pytest.approx(0.070, abs=0.001)

    b_eff = compute_effective_track_from_rotation([859, 859, 859, 859], [200.0] * 4, 0.070, 1.0)
    assert b_eff == pytest.approx(0.300, abs=0.005)

    stop_dist = compute_braking_distance_m(0.25, 0.20, 0.80, margin_m=0.10)
    assert stop_dist == pytest.approx(0.25 * 0.20 + 0.25**2 / 1.60 + 0.10, abs=1e-6)

    step = analyze_step_response([(0.0, 0.0), (0.2, 25.0), (0.4, 42.0), (0.6, 40.2), (0.8, 40.0), (1.0, 40.0)], 40.0)
    assert step.overshoot_pct == pytest.approx(5.0, abs=1e-4)
    assert step.rise_time_s == pytest.approx(0.4, abs=1e-6)


def test_real_cdr_serial_bandwidth_budget() -> None:
    ws_sz = len(serialize_message(WheelState()))
    imu_sz = len(serialize_message(ImuRaw()))
    st_sz = len(serialize_message(McuStatus()))
    cmd_sz = len(serialize_message(WheelCommand()))

    # 50 Hz WheelState + 50 Hz ImuRaw + 5 Hz McuStatus + 20 Hz WheelCommand exceeds 115200 baud!
    est_115k_high = estimate_serial_bandwidth(
        baudrate=115200,
        wheel_state_bytes=ws_sz,
        imu_bytes=imu_sz,
        status_bytes=st_sz,
        cmd_bytes=cmd_sz,
        wheel_state_hz=50.0,
        imu_hz=50.0,
        status_hz=5.0,
        cmd_hz=20.0,
    )
    assert est_115k_high.within_budget is False

    # Initial 115200 baud fits safely ONLY when rates are throttled (e.g. 15 Hz WheelState, 20 Hz ImuRaw, 2 Hz Status, 15 Hz Cmd)
    est_115k_safe = estimate_serial_bandwidth(
        baudrate=115200,
        wheel_state_bytes=ws_sz,
        imu_bytes=imu_sz,
        status_bytes=st_sz,
        cmd_bytes=cmd_sz,
        wheel_state_hz=15.0,
        imu_hz=20.0,
        status_hz=2.0,
        cmd_hz=15.0,
    )
    assert est_115k_safe.within_budget is True

    # 460800 baud handles full 50 Hz telemetry comfortably (< 45% wire utilization)
    est_460k = estimate_serial_bandwidth(
        baudrate=460800,
        wheel_state_bytes=ws_sz,
        imu_bytes=imu_sz,
        status_bytes=st_sz,
        cmd_bytes=cmd_sz,
        wheel_state_hz=50.0,
        imu_hz=50.0,
        status_hz=5.0,
        cmd_hz=20.0,
    )
    assert est_460k.within_budget is True
    assert est_460k.utilization_pct < 45.0


def test_cli_offline_doctor_and_config_validate(capsys) -> None:
    rc_doc = cli_main([
        "--robot-profile", str(REPO_ROOT / "config" / "robot_profile.yaml"),
        "--mission-profile", str(REPO_ROOT / "config" / "mission_igvc_draft.yaml"),
        "doctor", "--offline", "--json",
    ])
    assert rc_doc == 0
    out_doc = capsys.readouterr().out
    assert '"robot_profile"' in out_doc

    rc_cfg = cli_main([
        "--robot-profile", str(REPO_ROOT / "config" / "robot_profile.yaml"),
        "--mission-profile", str(REPO_ROOT / "config" / "mission_igvc_draft.yaml"),
        "config", "validate",
    ])
    assert rc_cfg == 0
    out_cfg = capsys.readouterr().out
    assert '"mission_live_ready": false' in out_cfg


def test_cli_parser_clear_invert_and_pid_options() -> None:
    from karv2_tools.cli import build_parser

    parser = build_parser()
    ns_clr = parser.parse_args(["clear"])
    assert ns_clr.command == "clear"

    ns_inv = parser.parse_args(["calibrate", "invert", "--fl", "1", "--fr", "0", "--yes"])
    assert ns_inv.cal_cmd == "invert" and ns_inv.fl == 1 and ns_inv.fr == 0 and ns_inv.yes is True

    ns_pid = parser.parse_args(["calibrate", "pid", "--wheel", "ALL", "--kp", "0.4", "--ki", "0.9", "--yes"])
    assert ns_pid.cal_cmd == "pid" and ns_pid.wheel == "ALL" and ns_pid.kp == 0.4 and ns_pid.ki == 0.9

    ns_diag = parser.parse_args(["diagnostics", "--duration-s", "2", "--require-scan", "--json"])
    assert ns_diag.command == "diagnostics"
    assert ns_diag.duration_s == 2.0 and ns_diag.require_scan is True and ns_diag.json is True


def test_mcu_config_sync_requires_matching_readback() -> None:
    from karv2_base.config_loader import load_and_validate_robot_profile
    from karv2_tools.cli import _robot_profile_path

    raw, _ = load_and_validate_robot_profile(_robot_profile_path(None))
    response = McuConfig.Response()
    response.accepted = True
    response.persisted = True
    response.encoder_ppr = list(raw["wheels"]["encoder_ppr"]["value"])
    response.motor_invert = list(raw["wheels"]["motor_invert"]["value"])
    for field in ("pid_kp", "pid_ki", "pid_kd", "pid_ff"):
        setattr(response, field, list(raw["wheels"][field]["value"]))
    for field in ("max_duty_pct", "watchdog_ms", "reversal_deadtime_ms", "stall_timeout_ms", "stall_min_delta_counts"):
        setattr(response, field, raw["mcu"][field]["value"])
    response.max_rpm = raw["mcu"]["max_rpm"]["value"]

    assert _config_matches_profile(response, raw)
    response.max_rpm += 1.0
    assert not _config_matches_profile(response, raw)


def test_cli_status_and_mission_json_serialize_numpy_ros_arrays(monkeypatch, capsys) -> None:
    import json
    from karv2_interfaces.msg import McuStatus, MissionStatus, SupervisorStatus, WheelState
    from karv2_tools import cli as cli_mod
    from karv2_tools import ros_client

    ws = WheelState()
    ws.encoder_count = [101, -202, 303, 404]
    ws.measured_rpm = [12.345, -12.345, 0.0, 5.5]
    ms = McuStatus()
    ms.state = WheelState.STATE_DISARMED
    ms.config_rev = 3
    sup = SupervisorStatus()
    sup.armed = False
    mis = MissionStatus()
    mis.state = MissionStatus.STATE_WAIT_FOR_ARM
    mis.step_index = 2
    mis.total_steps = 8
    mis.pose_x_m = 1.5
    mis.pose_y_m = 2.0
    mis.pose_yaw_rad = 0.0

    class FakeRosClient:
        def snapshot(self):
            return {"mcu_status": ms, "wheel_state": ws, "sup_status": sup, "mission_status": mis}

        def close(self, release_manual_motion: bool = False) -> None:
            pass

    monkeypatch.setattr(ros_client, "KarV2RosClient", FakeRosClient)
    monkeypatch.setattr(cli_mod.time, "sleep", lambda _s: None)
    ns = cli_mod.build_parser().parse_args(["status"])
    assert cli_mod._cmd_status(ns) == 0
    data = json.loads(capsys.readouterr().out)
    assert data["wheel_counts"] == [101, -202, 303, 404]
    assert data["mission_step"] == "2/8"

    ns_m = cli_mod.build_parser().parse_args(["mission", "status"])
    assert cli_mod._cmd_mission(ns_m) == 0
    mdata = json.loads(capsys.readouterr().out)
    assert mdata["step"] == "2/8"
    assert mdata["pose"] == [1.5, 2.0, 0.0]
