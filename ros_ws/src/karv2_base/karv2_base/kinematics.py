"""Pure differential/skid-steer kinematics, odometry, IMU, clock, and safety gate."""

from __future__ import annotations

import math
import threading
from dataclasses import dataclass, field


from .wheels import FL, FR, RL, RR, WHEEL_JOINT_NAMES, WHEEL_ORDER, by_side, side_means

UNOBSERVED_VARIANCE = 1e6

# Align with karv2_interfaces/msg/WheelState.msg
DIR_UNKNOWN = 0
DIR_FORWARD = 1
DIR_REVERSE = 2
DIR_ZERO = 3

# Align with karv2_interfaces/msg/SupervisorStatus.msg
GATE_REASON_OK = 0
GATE_REASON_DISARMED = 1
GATE_REASON_MCU_OFFLINE = 2
GATE_REASON_MCU_NOT_READY = 3
GATE_REASON_MCU_FAULT = 4
GATE_REASON_STOP_LATCHED = 5
GATE_REASON_SCAN_STALE = 6
GATE_REASON_ODOM_STALE = 7
GATE_REASON_IMU_STALE = 8
GATE_REASON_TF_UNAVAILABLE = 9
GATE_REASON_CMD_TIMEOUT = 10
GATE_REASON_TILT_EXCEEDED = 11
GATE_REASON_SLIP_OR_DISAGREEMENT = 12
GATE_REASON_CALIBRATION_INCOMPLETE = 13
GATE_REASON_OWNER_MISMATCH = 14
GATE_REASON_SIM_NO_ACTUATION = 15
GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN = 16

INHIBIT_UNKNOWN = 0
INHIBIT_ASSERTED_STOP = 1
INHIBIT_RELEASED_RUN = 2


def wrap_pi(angle_rad: float) -> float:
    return math.atan2(math.sin(angle_rad), math.cos(angle_rad))


def yaw_to_quat_xyzw(yaw_rad: float) -> tuple[float, float, float, float]:
    half = 0.5 * yaw_rad
    return (0.0, 0.0, math.sin(half), math.cos(half))


def diag_cov3(d0: float, d1: float, d2: float) -> tuple[float, ...]:
    return (d0, 0.0, 0.0, 0.0, d1, 0.0, 0.0, 0.0, d2)


def diag_cov6(x: float, y: float, z: float, r: float, p: float, yaw: float) -> tuple[float, ...]:
    return (
        x, 0.0, 0.0, 0.0, 0.0, 0.0,
        0.0, y, 0.0, 0.0, 0.0, 0.0,
        0.0, 0.0, z, 0.0, 0.0, 0.0,
        0.0, 0.0, 0.0, r, 0.0, 0.0,
        0.0, 0.0, 0.0, 0.0, p, 0.0,
        0.0, 0.0, 0.0, 0.0, 0.0, yaw,
    )


def twist_to_wheel_rpm(
    vx_mps: float,
    wz_rad_s: float,
    *,
    wheel_diameter_m: float,
    effective_track_width_m: float,
    max_rpm: float,
) -> tuple[float, float, float, float]:
    """Convert planar (vx, wz) into FL, FR, RL, RR RPM targets with curvature-preserving saturation."""
    if not math.isfinite(vx_mps) or not math.isfinite(wz_rad_s):
        raise ValueError("Twist components must be finite")
    if wheel_diameter_m <= 0.0 or effective_track_width_m <= 0.0 or max_rpm <= 0.0:
        raise ValueError("Geometry and max_rpm must be positive")

    v_left = vx_mps - wz_rad_s * (effective_track_width_m / 2.0)
    v_right = vx_mps + wz_rad_s * (effective_track_width_m / 2.0)
    circ = math.pi * wheel_diameter_m
    rpm_left = (60.0 * v_left) / circ
    rpm_right = (60.0 * v_right) / circ

    peak = max(abs(rpm_left), abs(rpm_right))
    if peak > max_rpm:
        scale = max_rpm / peak
        rpm_left *= scale
        rpm_right *= scale
    return by_side(rpm_left, rpm_right)


def wheel_rpm_to_twist(
    rpms: tuple[float, float, float, float],
    *,
    wheel_diameter_m: float,
    effective_track_width_m: float,
) -> tuple[float, float]:
    circ = math.pi * wheel_diameter_m
    left, right = side_means(rpms)
    v_left = left * circ / 60
    v_right = right * circ / 60
    vx = 0.5 * (v_left + v_right)
    wz = (v_right - v_left) / effective_track_width_m
    return (vx, wz)


class MonotonicMcuClock:
    """Maps (boot_id, mcu_stamp_us) onto strictly monotonic ROS nanoseconds per stream."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._boot_id: int | None = None
        self._base_ros_ns: dict[str, int] = {}
        self._base_mcu_us: dict[str, int] = {}
        self._last_stamp_ns: dict[str, int] = {}
        self._last_mcu_us: dict[str, int] = {}

    def stamp_ns(self, boot_id: int, mcu_stamp_us: int, host_now_ns: int, *, stream: str = "default") -> int | None:
        with self._lock:
            if host_now_ns <= 0:
                host_now_ns = 1
            if self._boot_id != boot_id:
                prev_max = max(self._last_stamp_ns.values(), default=0)
                self._boot_id = boot_id
                base_ns = max(host_now_ns, prev_max + 1)
                self._base_ros_ns = {stream: base_ns}
                self._base_mcu_us = {stream: mcu_stamp_us}
                self._last_stamp_ns = {stream: base_ns}
                self._last_mcu_us = {stream: mcu_stamp_us}
                return base_ns

            prev_mcu = self._last_mcu_us.get(stream)
            prev_ns = self._last_stamp_ns.get(stream, 0)
            if prev_mcu is None:
                base_ns = max(host_now_ns, prev_ns + 1)
                self._base_ros_ns[stream] = base_ns
                self._base_mcu_us[stream] = mcu_stamp_us
                self._last_mcu_us[stream] = mcu_stamp_us
                self._last_stamp_ns[stream] = base_ns
                return base_ns
            if mcu_stamp_us == prev_mcu:
                return None
            if mcu_stamp_us < prev_mcu:
                base_ns = max(host_now_ns, prev_ns + 1)
                self._base_ros_ns[stream] = base_ns
                self._base_mcu_us[stream] = mcu_stamp_us
                self._last_mcu_us[stream] = mcu_stamp_us
                self._last_stamp_ns[stream] = base_ns
                return base_ns

            candidate = max(1, self._base_ros_ns[stream] + (mcu_stamp_us - self._base_mcu_us[stream]) * 1000)
            if candidate <= prev_ns:
                candidate = prev_ns + 1
            self._last_mcu_us[stream] = mcu_stamp_us
            self._last_stamp_ns[stream] = candidate
            return candidate


def rotate_rpy_to_parent(
    vec: tuple[float, float, float],
    rpy_rad: tuple[float, float, float],
) -> tuple[float, float, float]:
    """Rotate a vector from child sensor frame into parent (base_link) using URDF extrinsic XYZ RPY."""
    roll, pitch, yaw = rpy_rad
    if roll == 0.0 and pitch == 0.0 and yaw == 0.0:
        return vec
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    x, y, z = vec
    # Rx(roll)
    y1 = cr * y - sr * z
    z1 = sr * y + cr * z
    # Ry(pitch)
    x2 = cp * x + sp * z1
    z2 = -sp * x + cp * z1
    # Rz(yaw)
    x3 = cy * x2 - sy * y1
    y3 = sy * x2 + cy * y1
    return (x3, y3, z2)


@dataclass(frozen=True)
class ImuResult:
    available: bool
    reason: str
    roll_rad: float = 0.0
    pitch_rad: float = 0.0
    tilt_ok: bool = True
    base_wz_rad_s: float = 0.0
    orientation_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    orientation_covariance: tuple[float, ...] = (-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    angular_velocity: tuple[float, float, float] = (0.0, 0.0, 0.0)
    angular_velocity_covariance: tuple[float, ...] = (0.0,) * 9
    linear_acceleration: tuple[float, float, float] = (0.0, 0.0, 0.0)
    linear_acceleration_covariance: tuple[float, ...] = (0.0,) * 9


def process_imu_raw(
    *,
    valid: bool,
    accel_m_s2: tuple[float, float, float],
    gyro_rad_s: tuple[float, float, float],
    gyro_bias_rad_s: tuple[float, float, float],
    accel_bias_m_s2: tuple[float, float, float],
    gyro_variance: float,
    accel_variance: float,
    max_tilt_roll_deg: float,
    max_tilt_pitch_deg: float,
    imu_rpy_rad: tuple[float, float, float] = (0.0, 0.0, 0.0),
) -> ImuResult:
    if not valid:
        return ImuResult(False, "imu_invalid")
    if any(not math.isfinite(v) for v in accel_m_s2) or any(not math.isfinite(v) for v in gyro_rad_s):
        return ImuResult(False, "imu_non_finite")

    ax = float(accel_m_s2[0]) - accel_bias_m_s2[0]
    ay = float(accel_m_s2[1]) - accel_bias_m_s2[1]
    az = float(accel_m_s2[2]) - accel_bias_m_s2[2]

    gx = float(gyro_rad_s[0]) - gyro_bias_rad_s[0]
    gy = float(gyro_rad_s[1]) - gyro_bias_rad_s[1]
    gz = float(gyro_rad_s[2]) - gyro_bias_rad_s[2]

    b_ax, b_ay, b_az = rotate_rpy_to_parent((ax, ay, az), imu_rpy_rad)
    _, _, b_gz = rotate_rpy_to_parent((gx, gy, gz), imu_rpy_rad)

    g_norm = math.sqrt(b_ax * b_ax + b_ay * b_ay + b_az * b_az)
    roll_rad = 0.0
    pitch_rad = 0.0
    tilt_ok = True
    if 3.0 < g_norm < 20.0:
        roll_rad = math.atan2(b_ay, b_az)
        pitch_rad = math.atan2(-b_ax, math.sqrt(b_ay * b_ay + b_az * b_az))
        if abs(math.degrees(roll_rad)) > max_tilt_roll_deg or abs(math.degrees(pitch_rad)) > max_tilt_pitch_deg:
            tilt_ok = False

    v_g = max(1e-9, gyro_variance)
    v_a = max(1e-9, accel_variance)
    return ImuResult(
        available=True,
        reason="ok",
        roll_rad=roll_rad,
        pitch_rad=pitch_rad,
        tilt_ok=tilt_ok,
        base_wz_rad_s=b_gz,
        orientation_xyzw=(0.0, 0.0, 0.0, 1.0),
        orientation_covariance=(-1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
        angular_velocity=(gx, gy, gz),
        angular_velocity_covariance=diag_cov3(v_g, v_g, v_g),
        linear_acceleration=(ax, ay, az),
        linear_acceleration_covariance=diag_cov3(v_a, v_a, v_a),
    )


@dataclass(frozen=True)
class OdomStepResult:
    available: bool
    reason: str
    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    orientation_xyzw: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 1.0)
    vx_mps: float = 0.0
    vyaw_rad_s: float = 0.0
    pose_covariance: tuple[float, ...] = ()
    twist_covariance: tuple[float, ...] = ()
    wheel_angles_rad: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    wheel_velocities_rad_s: tuple[float, float, float, float] = (0.0, 0.0, 0.0, 0.0)
    side_disagreement_mps: float = 0.0
    slip_detected: bool = False


@dataclass
class SkidSteerOdometry:
    wheel_diameter_m: float
    effective_track_width_m: float
    encoder_ppr: tuple[float, float, float, float]
    max_dt_s: float = 1.0
    max_side_disagreement_mps: float = 0.15
    pose_xy_var: float = 0.02
    pose_yaw_var: float = 0.15
    twist_vx_var: float = 0.04
    twist_vyaw_var: float = 0.20

    x_m: float = 0.0
    y_m: float = 0.0
    yaw_rad: float = 0.0
    wheel_angles_rad: list[float] = field(default_factory=lambda: [0.0, 0.0, 0.0, 0.0])
    _boot_id: int | None = None
    _prev_stamp_us: int | None = None
    _prev_counts: list[int] | None = None

    def reset_baseline(self) -> None:
        self._prev_stamp_us = None
        self._prev_counts = None

    def update(
        self,
        *,
        boot_id: int,
        mcu_stamp_us: int,
        encoder_valid: tuple[int, int, int, int],
        dir_estimate: tuple[int, int, int, int],
        encoder_count: tuple[int, int, int, int],
        imu_gz_rad_s: float | None = None,
    ) -> OdomStepResult:
        if self.wheel_diameter_m <= 0.0 or self.effective_track_width_m <= 0.0:
            return OdomStepResult(False, "invalid_geometry")
        for idx in range(4):
            if not encoder_valid[idx]:
                return OdomStepResult(False, f"encoder_invalid:{WHEEL_ORDER[idx]}")
            if self.encoder_ppr[idx] < 1.0:
                return OdomStepResult(False, f"uncalibrated_ppr:{WHEEL_ORDER[idx]}")

        if self._boot_id is not None and self._boot_id != boot_id:
            self._boot_id = boot_id
            self.reset_baseline()
        self._boot_id = boot_id

        counts = [int(c) for c in encoder_count]
        if self._prev_counts is None or self._prev_stamp_us is None:
            self._prev_counts = counts
            self._prev_stamp_us = mcu_stamp_us
            return self._zero_result("baseline_initialized")

        dt_us = mcu_stamp_us - self._prev_stamp_us
        if dt_us <= 0:
            return OdomStepResult(False, "non_positive_dt")
        dt_s = dt_us / 1_000_000.0
        if dt_s > self.max_dt_s:
            self._prev_counts = counts
            self._prev_stamp_us = mcu_stamp_us
            return OdomStepResult(False, "dt_exceeds_max_gap")

        circ = math.pi * self.wheel_diameter_m
        ds_wheels: list[float] = []
        d_angles: list[float] = []
        for idx in range(4):
            delta_cnt = counts[idx] - self._prev_counts[idx]
            if delta_cnt < 0:
                self._prev_counts = counts
                self._prev_stamp_us = mcu_stamp_us
                return OdomStepResult(False, f"counter_reset:{WHEEL_ORDER[idx]}")
            if delta_cnt == 0:
                sign = 0.0
            elif dir_estimate[idx] == DIR_FORWARD:
                sign = 1.0
            elif dir_estimate[idx] == DIR_REVERSE:
                sign = -1.0
            else:
                self._prev_counts = counts
                self._prev_stamp_us = mcu_stamp_us
                return OdomStepResult(False, f"unknown_direction:{WHEEL_ORDER[idx]}")

            revs = sign * (delta_cnt / self.encoder_ppr[idx])
            d_angles.append(revs * 2.0 * math.pi)
            ds_wheels.append(revs * circ)

        self._prev_counts = counts
        self._prev_stamp_us = mcu_stamp_us

        for idx in range(4):
            self.wheel_angles_rad[idx] += d_angles[idx]

        ds_left, ds_right = side_means(ds_wheels)
        ds_center = 0.5 * (ds_left + ds_right)
        d_yaw = (ds_right - ds_left) / self.effective_track_width_m

        yaw_mid = self.yaw_rad + 0.5 * d_yaw
        self.x_m += ds_center * math.cos(yaw_mid)
        self.y_m += ds_center * math.sin(yaw_mid)
        self.yaw_rad = wrap_pi(self.yaw_rad + d_yaw)

        vx = ds_center / dt_s
        vyaw = d_yaw / dt_s
        v_wheels = tuple(a / dt_s for a in d_angles)

        left_dis = abs(ds_wheels[FL] - ds_wheels[RL]) / dt_s
        right_dis = abs(ds_wheels[FR] - ds_wheels[RR]) / dt_s
        side_dis = max(left_dis, right_dis)
        imu_yaw_err = abs(vyaw - imu_gz_rad_s) if (imu_gz_rad_s is not None and math.isfinite(imu_gz_rad_s)) else 0.0
        slip = (side_dis > self.max_side_disagreement_mps) or (imu_yaw_err > 0.65)

        cov_scale = 1.0 + (8.0 if slip else 0.0) + min(4.0, abs(vyaw) * 2.0)
        return OdomStepResult(
            available=True,
            reason="ok",
            x_m=self.x_m,
            y_m=self.y_m,
            yaw_rad=self.yaw_rad,
            orientation_xyzw=yaw_to_quat_xyzw(self.yaw_rad),
            vx_mps=vx,
            vyaw_rad_s=vyaw,
            pose_covariance=diag_cov6(
                self.pose_xy_var * cov_scale,
                self.pose_xy_var * cov_scale,
                UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE,
                self.pose_yaw_var * cov_scale,
            ),
            twist_covariance=diag_cov6(
                self.twist_vx_var * cov_scale,
                UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE,
                self.twist_vyaw_var * cov_scale,
            ),
            wheel_angles_rad=(
                self.wheel_angles_rad[0],
                self.wheel_angles_rad[1],
                self.wheel_angles_rad[2],
                self.wheel_angles_rad[3],
            ),
            wheel_velocities_rad_s=(v_wheels[0], v_wheels[1], v_wheels[2], v_wheels[3]),
            side_disagreement_mps=side_dis,
            slip_detected=slip,
        )

    def _zero_result(self, reason: str) -> OdomStepResult:
        return OdomStepResult(
            available=True,
            reason=reason,
            x_m=self.x_m,
            y_m=self.y_m,
            yaw_rad=self.yaw_rad,
            orientation_xyzw=yaw_to_quat_xyzw(self.yaw_rad),
            vx_mps=0.0,
            vyaw_rad_s=0.0,
            pose_covariance=diag_cov6(
                self.pose_xy_var, self.pose_xy_var, UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE, UNOBSERVED_VARIANCE, self.pose_yaw_var,
            ),
            twist_covariance=diag_cov6(
                self.twist_vx_var, UNOBSERVED_VARIANCE, UNOBSERVED_VARIANCE,
                UNOBSERVED_VARIANCE, UNOBSERVED_VARIANCE, self.twist_vyaw_var,
            ),
            wheel_angles_rad=(
                self.wheel_angles_rad[0], self.wheel_angles_rad[1],
                self.wheel_angles_rad[2], self.wheel_angles_rad[3],
            ),
            wheel_velocities_rad_s=(0.0, 0.0, 0.0, 0.0),
        )


@dataclass(frozen=True)
class GateEvaluation:
    allowed: bool
    gate_reason: int
    must_stop: bool


def evaluate_supervisor_gate(
    *,
    armed: bool,
    autonomy_mode: bool,
    mcu_connected: bool,
    mcu_ready: bool,
    mcu_fault_flags: int,
    mcu_stop_latched: bool,
    calibration_valid: bool,
    odom_fresh: bool,
    imu_fresh: bool,
    scan_fresh: bool,
    tf_ready: bool,
    tilt_ok: bool,
    slip_ok: bool,
    cmd_fresh: bool,
    require_scan: bool,
    require_tf: bool,
    physical_inhibit: int = INHIBIT_UNKNOWN,
) -> GateEvaluation:
    if not mcu_connected:
        return GateEvaluation(False, GATE_REASON_MCU_OFFLINE, must_stop=True)
    if mcu_stop_latched:
        return GateEvaluation(False, GATE_REASON_STOP_LATCHED, must_stop=True)
    if mcu_fault_flags != 0:
        return GateEvaluation(False, GATE_REASON_MCU_FAULT, must_stop=True)
    if not mcu_ready:
        return GateEvaluation(False, GATE_REASON_MCU_NOT_READY, must_stop=True)
    if not armed:
        return GateEvaluation(False, GATE_REASON_DISARMED, must_stop=False)
    # The independent inhibit/cutoff feedback is required for every live
    # motion authority, including supervised manual driving.  Simulation
    # callers explicitly substitute RELEASED_RUN at the call site because
    # there is no physical actuator in simulation.  UNKNOWN is never
    # converted into a released state here.
    if physical_inhibit != INHIBIT_RELEASED_RUN:
        return GateEvaluation(False, GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN, must_stop=True)
    if not tilt_ok:
        return GateEvaluation(False, GATE_REASON_TILT_EXCEEDED, must_stop=True)
    if autonomy_mode:
        if not calibration_valid:
            return GateEvaluation(False, GATE_REASON_CALIBRATION_INCOMPLETE, must_stop=True)
        if not odom_fresh:
            return GateEvaluation(False, GATE_REASON_ODOM_STALE, must_stop=True)
        if not imu_fresh:
            return GateEvaluation(False, GATE_REASON_IMU_STALE, must_stop=True)
        if require_scan and not scan_fresh:
            return GateEvaluation(False, GATE_REASON_SCAN_STALE, must_stop=True)
        if require_tf and not tf_ready:
            return GateEvaluation(False, GATE_REASON_TF_UNAVAILABLE, must_stop=True)
        if not slip_ok:
            return GateEvaluation(False, GATE_REASON_SLIP_OR_DISAGREEMENT, must_stop=True)
    if not cmd_fresh:
        return GateEvaluation(False, GATE_REASON_CMD_TIMEOUT, must_stop=False)
    return GateEvaluation(True, GATE_REASON_OK, must_stop=False)


def simulated_feedback(target: float, actual: float) -> tuple[int, float]:
    """Hide simulator ground truth if coasting or still reversing."""
    if actual == 0:
        return DIR_ZERO, 0.0
    if target * actual <= 0:
        return DIR_UNKNOWN, math.nan
    return (DIR_FORWARD if target > 0 else DIR_REVERSE), actual
