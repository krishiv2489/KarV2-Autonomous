"""Pure calibration math, physics sanity bounds, and serial bandwidth estimation for KarV2."""

from __future__ import annotations

import math
import statistics
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class PprCalibrationResult:
    sample_pprs: tuple[float, ...]
    mean_ppr: float
    spread_pct: float
    acceptable: bool
    warning: str | None


def compute_ppr_from_samples(
    samples: Sequence[tuple[int, int, float]],
    *,
    max_spread_pct: float = 5.0,
) -> PprCalibrationResult:
    if len(samples) < 2:
        raise ValueError("At least 2 independent wheel revolution samples are required")
    pprs: list[float] = []
    for idx, (start_c, end_c, turns) in enumerate(samples):
        if not math.isfinite(turns) or turns <= 0.0:
            raise ValueError(f"Sample {idx}: turns must be > 0")
        delta = end_c - start_c
        if delta <= 0:
            raise ValueError(f"Sample {idx}: encoder delta must be > 0 (got {delta})")
        pprs.append(float(delta) / float(turns))

    mean_ppr = statistics.mean(pprs)
    spread_pct = ((max(pprs) - min(pprs)) / mean_ppr) * 100.0 if mean_ppr > 0.0 else 100.0
    warning = None
    acceptable = spread_pct <= max_spread_pct
    if not acceptable:
        warning = f"Sample spread {spread_pct:.2f}% exceeds {max_spread_pct:.1f}%; inspect optical sensor gap/glitches"
    return PprCalibrationResult(
        sample_pprs=tuple(pprs),
        mean_ppr=mean_ppr,
        spread_pct=spread_pct,
        acceptable=acceptable,
        warning=warning,
    )


@dataclass(frozen=True)
class ImuCalibrationResult:
    sample_count: int
    gyro_bias_rad_s: tuple[float, float, float]
    gyro_variance_rad2_s2: tuple[float, float, float]
    accel_mean_m_s2: tuple[float, float, float]
    gravity_norm_m_s2: float
    z_up_aligned: bool
    warnings: tuple[str, ...]


def compute_imu_calibration(
    gyro_samples: Sequence[tuple[float, float, float]],
    accel_samples: Sequence[tuple[float, float, float]],
) -> ImuCalibrationResult:
    if len(gyro_samples) < 20 or len(accel_samples) < 20:
        raise ValueError("At least 20 stationary IMU samples required")

    if len(gyro_samples) != len(accel_samples) or any(
        len(s) != 3 or not all(map(math.isfinite, s))
        for stream in (gyro_samples, accel_samples) for s in stream
    ):
        raise ValueError("Expected paired finite three-axis observations")
    if any(math.hypot(*s) > 0.05 for s in gyro_samples) or any(
        abs(math.hypot(*s) - 9.80665) > 0.6 for s in accel_samples
    ) or any(statistics.stdev(s[i] for s in accel_samples) > 0.15 for i in range(3)):
        raise ValueError("Motion or excessive sensor offset during capture")
    g_bias = []
    g_var = []
    for axis in range(3):
        vals = [s[axis] for s in gyro_samples]
        g_bias.append(statistics.mean(vals))
        g_var.append(max(1e-7, statistics.variance(vals)))

    a_mean = [statistics.mean([s[axis] for s in accel_samples]) for axis in range(3)]
    g_norm = math.sqrt(sum(v * v for v in a_mean))
    warnings: list[str] = []
    if not (8.8 <= g_norm <= 10.8):
        warnings.append(f"Gravity norm {g_norm:.3f} m/s^2 outside [8.8, 10.8]; check accel scaling/units")
    z_up = a_mean[2] > 0.85 * g_norm
    if not z_up:
        warnings.append(
            f"Gravity vector {tuple(round(v, 3) for v in a_mean)} not aligned with +Z up; set sensors.imu.rpy_rad!"
        )
    if max(g_var) > 0.05:
        warnings.append("High gyro variance during stationary capture; rover may not have been still")

    return ImuCalibrationResult(
        sample_count=len(gyro_samples),
        gyro_bias_rad_s=(g_bias[0], g_bias[1], g_bias[2]),
        gyro_variance_rad2_s2=(g_var[0], g_var[1], g_var[2]),
        accel_mean_m_s2=(a_mean[0], a_mean[1], a_mean[2]),
        gravity_norm_m_s2=g_norm,
        z_up_aligned=z_up,
        warnings=tuple(warnings),
    )


def compute_wheel_diameter_from_roll(
    measured_distance_m: float,
    delta_counts: Sequence[int],
    ppr: Sequence[float],
) -> float:
    if measured_distance_m <= 0.0:
        raise ValueError("measured_distance_m must be > 0")
    if len(delta_counts) != 4 or len(ppr) != 4:
        raise ValueError("Expected 4 wheels")
    revs = []
    for idx in range(4):
        if ppr[idx] < 1.0 or delta_counts[idx] <= 0:
            raise ValueError(f"Wheel {idx}: invalid ppr={ppr[idx]} or delta={delta_counts[idx]}")
        revs.append(delta_counts[idx] / ppr[idx])
    mean_revs = statistics.mean(revs)
    return measured_distance_m / (math.pi * mean_revs)


def compute_effective_track_from_rotation(
    delta_counts_mag: Sequence[int],
    ppr: Sequence[float],
    wheel_diameter_m: float,
    actual_turns: float,
) -> float:
    if wheel_diameter_m <= 0.0 or actual_turns <= 0.0:
        raise ValueError("wheel_diameter_m and actual_turns must be > 0")
    if len(delta_counts_mag) != 4 or len(ppr) != 4:
        raise ValueError("Expected 4 wheels")
    circ = math.pi * wheel_diameter_m
    ds_wheels = []
    for idx in range(4):
        if ppr[idx] < 1.0 or delta_counts_mag[idx] <= 0:
            raise ValueError(f"Wheel {idx}: invalid ppr/delta")
        ds_wheels.append((delta_counts_mag[idx] / ppr[idx]) * circ)
    ds_left = 0.5 * (ds_wheels[0] + ds_wheels[2])
    ds_right = 0.5 * (ds_wheels[1] + ds_wheels[3])
    return (ds_left + ds_right) / (2.0 * math.pi * actual_turns)


def compute_braking_distance_m(
    speed_mps: float,
    latency_s: float,
    decel_mps2: float,
    margin_m: float = 0.10,
) -> float:
    if speed_mps < 0.0 or latency_s < 0.0 or decel_mps2 <= 0.0 or margin_m < 0.0:
        raise ValueError("Invalid braking parameters")
    return speed_mps * latency_s + (speed_mps * speed_mps) / (2.0 * decel_mps2) + margin_m


@dataclass(frozen=True)
class StepMetrics:
    steady_state_rpm: float
    overshoot_pct: float
    rise_time_s: float | None
    peak_rpm: float


def analyze_step_response(
    samples_t_rpm: Sequence[tuple[float, float]],
    target_rpm: float,
) -> StepMetrics:
    if len(samples_t_rpm) < 5 or abs(target_rpm) < 1e-3:
        raise ValueError("Need >= 5 samples and non-zero target_rpm")
    sign = 1.0 if target_rpm > 0 else -1.0
    tgt_mag = abs(target_rpm)
    mags = [(t, sign * rpm) for t, rpm in samples_t_rpm]
    peak = max(r for _, r in mags)
    tail = [r for _, r in mags[max(1, (len(mags) * 3) // 4):]]
    steady = statistics.mean(tail)
    overshoot = max(0.0, ((peak - tgt_mag) / tgt_mag) * 100.0)
    t0 = mags[0][0]
    rise_t = None
    for t, r in mags:
        if r >= 0.9 * tgt_mag:
            rise_t = t - t0
            break
    return StepMetrics(
        steady_state_rpm=sign * steady,
        overshoot_pct=overshoot,
        rise_time_s=rise_t,
        peak_rpm=sign * peak,
    )


@dataclass(frozen=True)
class SerialBandwidthEstimate:
    baudrate: int
    raw_bytes_per_sec: float
    framed_bytes_per_sec: float
    link_capacity_bytes_per_sec: float
    utilization_pct: float
    within_budget: bool


def estimate_serial_bandwidth(
    *,
    baudrate: int,
    wheel_state_bytes: int,
    imu_bytes: int,
    status_bytes: int,
    cmd_bytes: int,
    wheel_state_hz: float,
    imu_hz: float,
    status_hz: float,
    cmd_hz: float,
    xrce_hdlc_overhead_per_msg: int = 32,
) -> SerialBandwidthEstimate:
    raw_bps = (
        wheel_state_bytes * wheel_state_hz
        + imu_bytes * imu_hz
        + status_bytes * status_hz
        + cmd_bytes * cmd_hz
    )
    framed_bps = (
        (wheel_state_bytes + xrce_hdlc_overhead_per_msg) * wheel_state_hz
        + (imu_bytes + xrce_hdlc_overhead_per_msg) * imu_hz
        + (status_bytes + xrce_hdlc_overhead_per_msg) * status_hz
        + (cmd_bytes + xrce_hdlc_overhead_per_msg) * cmd_hz
    )
    # 10 bits per byte (8N1 UART)
    cap_bps = baudrate / 10.0
    util_pct = (framed_bps / cap_bps) * 100.0
    return SerialBandwidthEstimate(
        baudrate=baudrate,
        raw_bytes_per_sec=raw_bps,
        framed_bytes_per_sec=framed_bps,
        link_capacity_bytes_per_sec=cap_bps,
        utilization_pct=util_pct,
        within_budget=(util_pct <= 75.0),
    )


def stationary_capture(imus, wheels, duration):
    """Require continuous, same-boot, disarmed hardware observations."""
    if not 1 <= duration <= 10 or not imus or not wheels:
        raise ValueError("Need 1–10 seconds of IMU and wheel data")
    boot = imus[0].boot_id
    identity = imus[0].imu_identity
    if not boot or identity not in (0x68, 0x70):
        raise ValueError("Unknown IMU or boot")
    for stream in (imus, wheels):
        if any(m.boot_id != boot for m in stream):
            raise ValueError("Boot changed during calibration")
        if (stream[-1].mcu_stamp_us - stream[0].mcu_stamp_us < duration * 800000 or
                any(not 0 < b.mcu_stamp_us - a.mcu_stamp_us <= 150000
                    for a, b in zip(stream, stream[1:]))):
            raise ValueError("Insufficient coverage, missing or repeated samples")
    for i in (0, -1):
        if abs(imus[i].mcu_stamp_us - wheels[i].mcu_stamp_us) > 150000:
            raise ValueError("Wheel and IMU intervals differ")
    for w in wheels:
        if (w.state != w.STATE_DISARMED or w.session_id or any(w.applied_duty_pct) or
                not all(w.encoder_valid) or tuple(w.encoder_count) != tuple(wheels[0].encoder_count)):
            raise ValueError("Wheel motion, active session or missing encoder data")
    for m in imus:
        if (not m.valid or m.imu_identity != identity or not m.publish_stamp_us or
                m.publish_stamp_us < m.mcu_stamp_us):
            raise ValueError("Invalid IMU, simulation or missing timing evidence")
    return compute_imu_calibration([tuple(map(float, m.gyro_rad_s)) for m in imus],
                                   [tuple(map(float, m.accel_m_s2)) for m in imus])
