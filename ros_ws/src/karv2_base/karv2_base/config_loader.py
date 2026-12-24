"""Typed YAML schema loader, validator, diff engine, and backup/save helpers for KarV2 profiles."""

from __future__ import annotations

import copy
import datetime as dt
import math
import shutil
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Any

import yaml

from .wheels import WHEEL_ORDER
from .motion_limits import Envelope, envelope, positive


class ProfileValidationError(ValueError):
    """Raised when robot or mission profile violates schema or safety bounds."""


def _validate_bounded_scalar(entry: Any, name: str, *, allow_int: bool = False) -> float:
    if not isinstance(entry, dict) or "value" not in entry:
        raise ProfileValidationError(f"{name} must be a typed parameter dict with 'value'")
    val = entry["value"]
    if isinstance(val, bool) or not isinstance(val, (int, float)) or not math.isfinite(float(val)):
        raise ProfileValidationError(f"{name}.value must be a finite number")
    num = float(val)
    if allow_int and isinstance(val, float) and not val.is_integer():
        raise ProfileValidationError(f"{name}.value must be an integer")
    lo = entry.get("min")
    hi = entry.get("max")
    if lo is not None and num < float(lo):
        raise ProfileValidationError(f"{name}.value={num} < min {lo}")
    if hi is not None and num > float(hi):
        raise ProfileValidationError(f"{name}.value={num} > max {hi}")
    if "origin" in entry and entry["origin"] not in {"provisional", "measured"}:
        raise ProfileValidationError(f"{name}.origin={entry['origin']!r} invalid")
    return num


def _validate_bounded_list(entry: Any, name: str, *, length: int, allow_int: bool = False) -> list[float]:
    if not isinstance(entry, dict) or "value" not in entry:
        raise ProfileValidationError(f"{name} must be a typed parameter dict with 'value'")
    vals = entry["value"]
    if not isinstance(vals, list) or len(vals) != length:
        raise ProfileValidationError(f"{name}.value must be a list of length {length}")
    lo = entry.get("min")
    hi = entry.get("max")
    parsed: list[float] = []
    for idx, raw in enumerate(vals):
        if isinstance(raw, bool) or not isinstance(raw, (int, float)) or not math.isfinite(float(raw)):
            raise ProfileValidationError(f"{name}.value[{idx}] must be finite number")
        num = float(raw)
        if allow_int and int(raw) != raw:
            raise ProfileValidationError(f"{name}.value[{idx}] must be integer")
        if lo is not None and num < float(lo):
            raise ProfileValidationError(f"{name}.value[{idx}]={num} < min {lo}")
        if hi is not None and num > float(hi):
            raise ProfileValidationError(f"{name}.value[{idx}]={num} > max {hi}")
        parsed.append(num)
    return parsed


@dataclass(frozen=True)
class RobotProfileSummary:
    profile_name: str
    revision: int
    calibration_date: str | None
    baudrate: int
    encoder_ppr: tuple[float, float, float, float]
    motor_invert: tuple[int, int, int, int]
    pid_kp: tuple[float, float, float, float]
    pid_ki: tuple[float, float, float, float]
    pid_kd: tuple[float, float, float, float]
    pid_ff: tuple[float, float, float, float]
    max_duty_pct: int
    max_rpm: float
    watchdog_ms: int
    reversal_deadtime_ms: int
    stall_timeout_ms: int
    wheel_diameter_m: float
    wheelbase_m: float
    track_width_m: float
    effective_track_width_m: float
    footprint_polygon_m: tuple[tuple[float, float], ...]
    imu_rpy_rad: tuple[float, float, float]
    gyro_bias_rad_s: tuple[float, float, float]
    accel_bias_m_s2: tuple[float, float, float]
    gyro_variance_rad2_s2: float
    accel_variance_m2_s4: float
    max_linear_vel_mps: float
    max_angular_vel_rad_s: float
    max_tilt_roll_deg: float
    max_tilt_pitch_deg: float
    max_side_disagreement_mps: float
    scan_timeout_s: float
    odom_timeout_s: float
    imu_timeout_s: float
    cmd_timeout_s: float
    provisional_fields: tuple[str, ...]
    motion: Envelope | None = None

    @property
    def ppr_calibrated(self) -> bool:
        return all(p >= 1.0 for p in self.encoder_ppr)


def load_and_validate_robot_profile(path: Path, *, simulated: bool = False) -> tuple[dict[str, Any], RobotProfileSummary]:
    if not path.is_file():
        raise ProfileValidationError(f"Robot profile not found: {path}")
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ProfileValidationError("Robot profile root must be YAML mapping")
    for key in ("metadata", "mcu", "wheels", "geometry", "sensors", "safety"):
        if key not in raw or not isinstance(raw[key], dict):
            raise ProfileValidationError(f"Missing section '{key}' in robot profile")

    meta = raw["metadata"]
    if meta.get("schema_version") != 1:
        raise ProfileValidationError(f"Unsupported schema_version: {meta.get('schema_version')}")
    rev = meta.get("revision")
    if not isinstance(rev, int) or rev < 1:
        raise ProfileValidationError("metadata.revision must be integer >= 1")

    mcu = raw["mcu"]
    baud = int(mcu.get("baudrate", 0))
    if baud not in {115200, 230400, 460800, 921600}:
        raise ProfileValidationError(f"Unsupported mcu.baudrate={baud}")

    wd_ms = int(_validate_bounded_scalar(mcu.get("watchdog_ms"), "mcu.watchdog_ms", allow_int=True))
    if not 50 <= wd_ms <= 300:
        raise ProfileValidationError("mcu.watchdog_ms must be 50–300 ms")
    rev_ms = int(_validate_bounded_scalar(mcu.get("reversal_deadtime_ms"), "mcu.reversal_deadtime_ms", allow_int=True))
    if not 80 <= rev_ms <= 1000:
        raise ProfileValidationError("mcu.reversal_deadtime_ms must be 80–1000 ms")
    stall_ms = int(_validate_bounded_scalar(mcu.get("stall_timeout_ms"), "mcu.stall_timeout_ms", allow_int=True))
    max_duty = int(_validate_bounded_scalar(mcu.get("max_duty_pct"), "mcu.max_duty_pct", allow_int=True))
    if not 150 <= stall_ms <= 600:
        raise ProfileValidationError("mcu.stall_timeout_ms must be 150–600 ms")
    if not 1 <= max_duty <= 35:
        raise ProfileValidationError("mcu.max_duty_pct must be 1–35")
    max_rpm = float(_validate_bounded_scalar(mcu.get("max_rpm"), "mcu.max_rpm"))

    if not 5 <= max_rpm <= 150:
        raise ProfileValidationError("mcu.max_rpm must be 5–150 RPM")

    wheels = raw["wheels"]
    if wheels.get("order") != list(WHEEL_ORDER):
        raise ProfileValidationError("wheels.order must be ['FL', 'FR', 'RL', 'RR']")
    ppr = tuple(_validate_bounded_list(wheels.get("encoder_ppr"), "wheels.encoder_ppr", length=4))
    if any(x != 0 and not 1 <= x <= 100000 for x in ppr):
        raise ProfileValidationError("PPR must be zero or within firmware bounds")
    invert = tuple(int(v) for v in _validate_bounded_list(wheels.get("motor_invert"), "wheels.motor_invert", length=4, allow_int=True))
    if any(bit not in (0, 1) for bit in invert):
        raise ProfileValidationError("motor_invert requires one binary flag per wheel")
    kp = tuple(_validate_bounded_list(wheels.get("pid_kp"), "wheels.pid_kp", length=4))
    ki = tuple(_validate_bounded_list(wheels.get("pid_ki"), "wheels.pid_ki", length=4))
    kd = tuple(_validate_bounded_list(wheels.get("pid_kd"), "wheels.pid_kd", length=4))
    ff = tuple(_validate_bounded_list(wheels.get("pid_ff"), "wheels.pid_ff", length=4))

    geom = raw["geometry"]
    wheel_d = _validate_bounded_scalar(geom.get("wheel_diameter_m"), "geometry.wheel_diameter_m")
    wheelbase = _validate_bounded_scalar(geom.get("wheelbase_m"), "geometry.wheelbase_m")
    track = _validate_bounded_scalar(geom.get("track_width_m"), "geometry.track_width_m")
    eff_track = _validate_bounded_scalar(geom.get("effective_track_width_m"), "geometry.effective_track_width_m")
    # Validate remaining dimensional entries too
    for gkey in (
        "wheel_width_m", "chassis_length_m", "chassis_width_m", "chassis_height_m",
        "chassis_underside_height_m",
        "chassis_z_offset_m", "upper_deck_length_m", "upper_deck_width_m",
        "upper_deck_height_m", "upper_deck_z_offset_m", "chassis_mass_kg", "wheel_mass_kg",
    ):
        _validate_bounded_scalar(geom.get(gkey), f"geometry.{gkey}")

    footprint_entry = geom.get("footprint_polygon_m")
    if not isinstance(footprint_entry, dict) or not isinstance(footprint_entry.get("value"), list):
        raise ProfileValidationError("geometry.footprint_polygon_m must be a typed polygon list")
    footprint_points: list[tuple[float, float]] = []
    for idx, point in enumerate(footprint_entry["value"]):
        if (
            not isinstance(point, list)
            or len(point) != 2
            or any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(float(v)) for v in point)
        ):
            raise ProfileValidationError(f"geometry.footprint_polygon_m.value[{idx}] must be a finite [x, y] pair")
        footprint_points.append((float(point[0]), float(point[1])))
    if len(footprint_points) < 3:
        raise ProfileValidationError("geometry.footprint_polygon_m.value must contain at least 3 points")

    sensors = raw["sensors"]
    imu = sensors.get("imu", {})
    _validate_bounded_list(imu.get("xyz_m"), "sensors.imu.xyz_m", length=3)
    imu_rpy = tuple(_validate_bounded_list(imu.get("rpy_rad"), "sensors.imu.rpy_rad", length=3))
    gb = tuple(_validate_bounded_list(imu.get("gyro_bias_rad_s"), "sensors.imu.gyro_bias_rad_s", length=3))
    ab = tuple(_validate_bounded_list(imu.get("accel_bias_m_s2"), "sensors.imu.accel_bias_m_s2", length=3))
    g_var = _validate_bounded_scalar(imu.get("gyro_variance_rad2_s2"), "sensors.imu.gyro_variance_rad2_s2")
    a_var = _validate_bounded_scalar(imu.get("accel_variance_m2_s4"), "sensors.imu.accel_variance_m2_s4")

    lidar = sensors.get("lidar", {})
    _validate_bounded_list(lidar.get("xyz_m"), "sensors.lidar.xyz_m", length=3)
    _validate_bounded_list(lidar.get("rpy_rad"), "sensors.lidar.rpy_rad", length=3)

    safety = raw["safety"]
    max_vx = _validate_bounded_scalar(safety.get("max_linear_vel_mps"), "safety.max_linear_vel_mps")
    max_wz = _validate_bounded_scalar(safety.get("max_angular_vel_rad_s"), "safety.max_angular_vel_rad_s")
    max_roll = _validate_bounded_scalar(safety.get("max_tilt_roll_deg"), "safety.max_tilt_roll_deg")
    max_pitch = _validate_bounded_scalar(safety.get("max_tilt_pitch_deg"), "safety.max_tilt_pitch_deg")
    max_dis = _validate_bounded_scalar(safety.get("max_side_disagreement_mps"), "safety.max_side_disagreement_mps")
    scan_to = _validate_bounded_scalar(safety.get("scan_timeout_s"), "safety.scan_timeout_s")
    odom_to = _validate_bounded_scalar(safety.get("odom_timeout_s"), "safety.odom_timeout_s")
    imu_to = _validate_bounded_scalar(safety.get("imu_timeout_s"), "safety.imu_timeout_s")
    cmd_to = _validate_bounded_scalar(safety.get("cmd_timeout_s"), "safety.cmd_timeout_s")

    provisional: list[str] = []
    def _collect_provisional(node: Any, prefix: str) -> None:
        if isinstance(node, dict):
            if "origin" in node and node["origin"] == "provisional":
                provisional.append(prefix)
            else:
                for k, v in node.items():
                    _collect_provisional(v, f"{prefix}.{k}" if prefix else k)

    _collect_provisional(raw, "")

    summary = RobotProfileSummary(
        profile_name=str(meta.get("profile_name", "karv2_default")),
        revision=rev,
        calibration_date=meta.get("calibration_date"),
        baudrate=baud,
        encoder_ppr=(ppr[0], ppr[1], ppr[2], ppr[3]),
        motor_invert=(invert[0], invert[1], invert[2], invert[3]),
        pid_kp=(kp[0], kp[1], kp[2], kp[3]),
        pid_ki=(ki[0], ki[1], ki[2], ki[3]),
        pid_kd=(kd[0], kd[1], kd[2], kd[3]),
        pid_ff=(ff[0], ff[1], ff[2], ff[3]),
        max_duty_pct=max_duty,
        max_rpm=max_rpm,
        watchdog_ms=wd_ms,
        reversal_deadtime_ms=rev_ms,
        stall_timeout_ms=stall_ms,
        wheel_diameter_m=wheel_d,
        wheelbase_m=wheelbase,
        track_width_m=track,
        effective_track_width_m=eff_track,
        footprint_polygon_m=tuple(footprint_points),
        imu_rpy_rad=(imu_rpy[0], imu_rpy[1], imu_rpy[2]),
        gyro_bias_rad_s=(gb[0], gb[1], gb[2]),
        accel_bias_m_s2=(ab[0], ab[1], ab[2]),
        gyro_variance_rad2_s2=g_var,
        accel_variance_m2_s4=a_var,
        max_linear_vel_mps=max_vx,
        max_angular_vel_rad_s=max_wz,
        max_tilt_roll_deg=max_roll,
        max_tilt_pitch_deg=max_pitch,
        max_side_disagreement_mps=max_dis,
        scan_timeout_s=scan_to,
        odom_timeout_s=odom_to,
        imu_timeout_s=imu_to,
        cmd_timeout_s=cmd_to,
        provisional_fields=tuple(provisional),
    )
    for section, fields in ((mcu, ("max_rpm", "max_duty_pct", "watchdog_ms",
                                   "reversal_deadtime_ms", "stall_timeout_ms")),
                            (safety, tuple(safety))):
        for field in fields:
            for key in ("reason", "units", "origin"):
                if not isinstance(section[field].get(key), str) or not section[field][key].strip():
                    raise ProfileValidationError(f"{field} requires {key}")
    evidence = raw.get("motion")
    try:
        limits = envelope(summary, evidence)
        if limits and wheels["encoder_ppr"].get("origin") != "measured":
            raise ProfileValidationError("loaded motion requires measured PPR")
        if simulated:
            simulated_ppr = positive(evidence.get("simulation_ppr"))
            summary = replace(summary, encoder_ppr=(simulated_ppr,) * 4)
            limits = envelope(summary, evidence, simulated=True)
    except ValueError as exc:
        raise ProfileValidationError(str(exc)) from exc
    return raw, replace(summary, motion=limits)


def diff_profiles(old: dict[str, Any], new: dict[str, Any], prefix: str = "") -> list[tuple[str, Any, Any]]:
    """Return list of (dotted_path, old_val, new_val) differences for staged review."""
    diffs: list[tuple[str, Any, Any]] = []
    if isinstance(old, dict) and isinstance(new, dict):
        all_keys = sorted(set(old.keys()) | set(new.keys()))
        for k in all_keys:
            path = f"{prefix}.{k}" if prefix else k
            if k not in old:
                diffs.append((path, None, new[k]))
            elif k not in new:
                diffs.append((path, old[k], None))
            else:
                diffs.extend(diff_profiles(old[k], new[k], path))
    elif old != new:
        diffs.append((prefix, old, new))
    return diffs


def save_robot_profile_with_backup(path: Path, updated: dict[str, Any], *, backup_dir: Path | None = None) -> Path:
    """Validate candidate robot profile, archive timestamped backup, and atomically write YAML."""
    tmp_path = path.with_suffix(".yaml.tmp")
    candidate = copy.deepcopy(updated)
    tmp_path.write_text(yaml.safe_dump(candidate, sort_keys=False), encoding="utf-8")
    try:
        load_and_validate_robot_profile(tmp_path)
    except Exception:
        tmp_path.unlink(missing_ok=True)
        raise

    stamp = dt.datetime.now(dt.timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    bdir = backup_dir if backup_dir is not None else (path.parent / "backups")
    bdir.mkdir(parents=True, exist_ok=True)
    backup_file = bdir / f"{path.stem}_{stamp}.yaml"
    if path.exists():
        shutil.copy2(path, backup_file)
    tmp_path.replace(path)
    return backup_file


def validate_mission_profile(path: Path, *, require_approved_for_live: bool = True) -> tuple[dict[str, Any], list[str]]:
    """Load mission profile and return (parsed_dict, blocking_issues)."""
    if not path.is_file():
        raise ProfileValidationError(f"Mission profile not found: {path}")
    raw = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict):
        raise ProfileValidationError("Mission profile root must be YAML mapping")
    for req in ("metadata", "field", "rules_confirmation", "zones", "checkpoints", "limits"):
        if req not in raw:
            raise ProfileValidationError(f"Missing section '{req}' in mission profile")

    issues: list[str] = []
    meta = raw["metadata"]
    if meta.get("schema_version") != 1:
        raise ProfileValidationError("Unsupported mission schema_version")
    if require_approved_for_live and meta.get("approved") is not True:
        issues.append("mission_profile.metadata.approved is false or invalid (requires boolean true) (draft diagram coordinates not field-surveyed)")
    if require_approved_for_live and meta.get("origin") != "surveyed_field":
        issues.append(f"mission_profile.metadata.origin={meta.get('origin')!r} != 'surveyed_field'")

    rules = raw["rules_confirmation"]
    if require_approved_for_live:
        for key in ("start_trigger_mode", "prior_mapping_permitted", "stop_sign_trigger_mode", "scoring_and_boundary_faults"):
            val = rules.get(key)
            if val is None or (isinstance(val, str) and val.strip().lower() in ("", "unconfirmed", "unknown")):
                issues.append(f"rules_confirmation.{key} is unconfirmed")
        if rules.get("start_trigger_mode") != "operator_local_arm":
            issues.append("Only the operator_local_arm start trigger is implemented")
        if rules.get("prior_mapping_permitted") is not True:
            issues.append("The current live mission launch requires an approved prior map")
        if rules.get("stop_sign_trigger_mode") not in ("surveyed_checkpoint", "camera_vision", "both"):
            issues.append("Unsupported stop sign trigger mode")
        for dkey in ("dwell_nav_stop_s", "dwell_stop_action_s"):
            val = rules.get(dkey)
            if type(val) not in (int, float) or not math.isfinite(val) or val < 0.0:
                issues.append(f"rules_confirmation.{dkey} is null/unconfirmed")

    checkpoints = raw.get("checkpoints")
    if not isinstance(checkpoints, list) or len(checkpoints) == 0:
        raise ProfileValidationError("Mission profile must define >= 1 checkpoint")
    if require_approved_for_live:
        def positive(value):
            return type(value) in (int, float) and math.isfinite(value) and value > 0

        for section, keys in (
            ("field", ("active_width_m", "active_height_m", "geofence_margin_m")),
            ("limits", ("mission_total_timeout_s", "stationary_verify_s", "stationary_vel_threshold_mps",
                        "stationary_wz_threshold_rad_s", "pose_cov_xy_max_m2", "pose_cov_yaw_max_rad2")),
        ):
            for key in keys:
                if not positive(raw[section].get(key)):
                    issues.append(f"Invalid {section}.{key}")
        for cp in checkpoints:
            if not isinstance(cp, dict) or any(type(cp.get(k)) not in (float, int) or not math.isfinite(cp[k])
                                               for k in ("x_m", "y_m", "yaw_rad")):
                issues.append("Invalid checkpoint coordinates")
                break
            if any(not positive(cp.get(k, 1))
                   for k in ("timeout_s", "xy_tolerance_m", "yaw_tolerance_rad")):
                issues.append("Invalid checkpoint timeout or tolerance")
                break
    return raw, issues


def node_profile(path: str, *, simulated: bool) -> RobotProfileSummary:
    """Resolve the same installed YAML for standalone nodes and launch."""
    if not path:
        from ament_index_python.packages import get_package_share_directory
        path = Path(get_package_share_directory("karv2_description")) / "config/robot_profile.yaml"
    return load_and_validate_robot_profile(Path(path), simulated=simulated)[1]
