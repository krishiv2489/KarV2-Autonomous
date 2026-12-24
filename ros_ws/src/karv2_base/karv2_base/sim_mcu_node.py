"""Deterministic simulated MCU + 2D IGVC course LiDAR publisher for --mode sim and integration tests."""

from __future__ import annotations

import math
import threading
import time
from typing import Sequence

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from .arm_policy import arm_limits
from .config_loader import node_profile
from .motion_limits import supports_session
from .kinematics import simulated_feedback, wheel_rpm_to_twist
from karv2_interfaces.msg import ImuRaw, McuStatus, WheelCommand, WheelState
from karv2_interfaces.srv import McuArm, McuConfig, McuStop, McuWheelTest


def _ray_aabb_distance(ox: float, oy: float, dx: float, dy: float, xmin: float, ymin: float, xmax: float, ymax: float) -> float | None:
    tmin = 0.0
    tmax = 100.0
    for o, d, lo, hi in ((ox, dx, xmin, xmax), (oy, dy, ymin, ymax)):
        if abs(d) < 1e-9:
            if o < lo or o > hi:
                return None
        else:
            inv = 1.0 / d
            t1 = (lo - o) * inv
            t2 = (hi - o) * inv
            if t1 > t2:
                t1, t2 = t2, t1
            tmin = max(tmin, t1)
            tmax = min(tmax, t2)
            if tmin > tmax:
                return None
    return tmin if tmin >= 0.0 else None


class KarV2SimMcuNode(Node):
    """Virtual ESP32 MCU + 2D raycast LaserScan for software-only sim/regression testing."""

    def __init__(self, *, external_physics=False) -> None:
        super().__init__("karv2_sim_mcu")
        self.declare_parameter("start_x_m", 1.5)
        self.declare_parameter("start_y_m", 1.5)
        self.declare_parameter("start_yaw_rad", 0.0)
        self.declare_parameter("robot_profile", "")
        p = self._profile = node_profile(self.get_parameter("robot_profile").value, simulated=True)
        self.declare_parameter("publish_scan", True)
        self.declare_parameter("laser_offset_x_m", 0.0)

        self._x = float(self.get_parameter("start_x_m").value)
        self._y = float(self.get_parameter("start_y_m").value)
        self._yaw = float(self.get_parameter("start_yaw_rad").value)
        self._wheel_d = p.wheel_diameter_m
        self._track = p.effective_track_width_m
        self._ppr = list(p.encoder_ppr)
        self._publish_scan = bool(self.get_parameter("publish_scan").value)
        self._laser_dx = float(self.get_parameter("laser_offset_x_m").value)

        self._lock = threading.Lock()
        self._external_physics = external_physics
        self._boot_id = 0x51A00001
        self._start_ns = time.monotonic_ns()
        self._sample_seq = 0
        self._config_rev = 1
        self._config_gen = 1
        self._persisted = not external_physics
        self._state = WheelState.STATE_DISARMED
        self._owner = WheelCommand.OWNER_NONE
        self._session_id = 0
        self._last_seq = 0
        self._last_cmd_ms = 0
        self._watchdog_ms = p.watchdog_ms
        self._lease_ms = self._watchdog_ms
        self._faults = 0
        self._max_duty = p.max_duty_pct
        self._deadtime_ms = p.reversal_deadtime_ms
        self._stall_ms = p.stall_timeout_ms
        self._max_rpm = p.max_rpm
        self._target_rpm = [0.0, 0.0, 0.0, 0.0]
        self._actual_rpm = [0.0, 0.0, 0.0, 0.0]
        self._counts_float = [0.0, 0.0, 0.0, 0.0]
        self._encoder_count = [0, 0, 0, 0]
        self._invert = list(p.motor_invert)
        self._pid_kp = list(p.pid_kp)
        self._pid_ki = list(p.pid_ki)
        self._pid_kd = list(p.pid_kd)
        self._pid_ff = list(p.pid_ff)

        # Publishers matching real ESP32 QoS
        self._ws_pub = self.create_publisher(WheelState, "/karv2/mcu/wheel_state", qos_profile_sensor_data)
        self._imu_pub = self.create_publisher(ImuRaw, "/karv2/mcu/imu", qos_profile_sensor_data)
        self._st_pub = self.create_publisher(McuStatus, "/karv2/mcu/status", 10)
        self._scan_pub = self.create_publisher(LaserScan, "/scan", qos_profile_sensor_data)

        self.create_subscription(WheelCommand, "/karv2/mcu/wheel_command", self._on_cmd, 10)
        self.create_service(McuArm, "/karv2/mcu/arm", self._on_arm)
        self.create_service(McuStop, "/karv2/mcu/stop", self._on_stop)
        self.create_service(McuConfig, "/karv2/mcu/config", self._on_config)
        self.create_service(McuWheelTest, "/karv2/mcu/wheel_test", self._on_wheel_test)

        self._prev_t = time.monotonic()
        self._status_timer = self.create_timer(0.25, self._pub_status)
        if external_physics:
            return
        self._sim_timer = self.create_timer(0.025, self._step_physics)  # 40 Hz
        if self._publish_scan:
            self._scan_timer = self.create_timer(0.125, self._pub_scan)  # 8 Hz A1M8 realistic rate

        self.get_logger().warn("[SIMULATION ONLY — NO PHYSICAL ACTUATOR MOTION] Virtual MCU & IGVC LiDAR active")

    def _now_us(self) -> int:
        return (time.monotonic_ns() - self._start_ns) // 1000

    def _ready(self):
        return True

    def _on_arm(self, req: McuArm.Request, res: McuArm.Response) -> McuArm.Response:
        with self._lock:
            limits = arm_limits(req.max_duty_pct, req.max_rpm,
                                mcu_duty=self._max_duty, mcu_rpm=self._max_rpm)
            if self._state in {WheelState.STATE_FAULT, WheelState.STATE_STOP_LATCHED}:
                res.accepted = False
                res.reject_reason = (McuArm.Response.REJECT_FAULT_ACTIVE if self._faults
                                     else McuArm.Response.REJECT_STOP_LATCHED)
            elif self._state != WheelState.STATE_DISARMED:
                res.accepted = False
                res.reject_reason = McuArm.Response.REJECT_ALREADY_ARMED
            elif req.expected_config_rev != self._config_rev:
                res.accepted = False
                res.reject_reason = McuArm.Response.REJECT_CONFIG_REV_MISMATCH
            elif not self._ready():
                res.accepted = False
                res.reject_reason = McuArm.Response.REJECT_MOTOR_HW_NOT_READY
            elif (req.mode not in (McuArm.Request.MODE_ARM_IDLE, McuArm.Request.MODE_ARM_BENCH_DUTY,
                                   McuArm.Request.MODE_ARM_AUTONOMY_RPM)
                  or not req.session_id or not 1 <= req.owner_id <= WheelCommand.OWNER_CALIBRATION):
                res.accepted = False
                res.reject_reason = McuArm.Response.REJECT_INVALID_LIMITS
            elif limits is None or (req.mode == McuArm.Request.MODE_ARM_AUTONOMY_RPM
                                    and not supports_session(self._profile.motion, *limits)):
                res.accepted = False
                res.reject_reason = McuArm.Response.REJECT_INVALID_LIMITS
            elif req.mode == McuArm.Request.MODE_ARM_AUTONOMY_RPM and any(p < 1.0 for p in self._ppr):
                res.accepted = False
                res.reject_reason = McuArm.Response.REJECT_PPR_UNCALIBRATED
            else:
                self._state = WheelState.STATE_ARMED_IDLE
                self._session_duty, self._session_rpm = limits
                self._arm_mode = req.mode
                self._owner = int(req.owner_id)
                self._session_id = int(req.session_id)
                self._last_seq = 0
                self._lease_ms = self._watchdog_ms
                self._last_cmd_ms = int(self._now_us() // 1000)
                res.accepted = True
                res.reject_reason = McuArm.Response.REJECT_NONE
            res.state = self._state
            res.owner_id = self._owner
            res.request_id = req.request_id
            res.active_session_id = self._session_id
            res.config_rev = self._config_rev
            res.boot_id = self._boot_id
        return res

    def _on_stop(self, req: McuStop.Request, res: McuStop.Response) -> McuStop.Response:
        with self._lock:
            self._session_id = 0
            self._owner = WheelCommand.OWNER_NONE
            self._target_rpm = [0.0, 0.0, 0.0, 0.0]
            self._actual_rpm = [0.0, 0.0, 0.0, 0.0]
            if req.latch_stop:
                self._state = WheelState.STATE_FAULT if self._faults else WheelState.STATE_STOP_LATCHED
            elif req.clear_latch_and_fault:
                self._faults = 0
                self._state = WheelState.STATE_DISARMED
            elif self._state not in (WheelState.STATE_FAULT, WheelState.STATE_STOP_LATCHED):
                self._state = WheelState.STATE_DISARMED
            res.accepted = not (req.latch_stop and req.clear_latch_and_fault)
            res.state = self._state
            res.request_id = req.request_id
            res.fault_flags = self._faults
            res.boot_id = self._boot_id
        return res

    def _on_config(self, req: McuConfig.Request, res: McuConfig.Response) -> McuConfig.Response:
        p = self._profile
        if req.operation == McuConfig.Request.OP_RESET_DEFAULTS:
            # Reset uses profile defaults and ignores payload values, just as on the MCU.
            for field in ("encoder_ppr", "motor_invert", "pid_kp", "pid_ki", "pid_kd", "pid_ff"):
                setattr(req, field, list(getattr(p, field)))
            for field in ("max_duty_pct", "max_rpm", "watchdog_ms", "reversal_deadtime_ms", "stall_timeout_ms"):
                setattr(req, field, getattr(p, field))
        with self._lock:
            if req.operation != McuConfig.Request.OP_READ:
                if req.operation not in (McuConfig.Request.OP_STAGE_RAM, McuConfig.Request.OP_COMMIT_NVS,
                                         McuConfig.Request.OP_RESET_DEFAULTS):
                    res.accepted = False
                    res.reject_reason = McuConfig.Response.REJECT_INVALID_RANGE
                elif self._state != WheelState.STATE_DISARMED:
                    res.accepted = False
                    res.reject_reason = McuConfig.Response.REJECT_MOTION_ACTIVE
                elif req.expected_config_rev != self._config_rev:
                    res.accepted = False
                    res.reject_reason = McuConfig.Response.REJECT_REV_CONFLICT
                elif not (1 <= req.max_duty_pct <= p.max_duty_pct and 5 <= req.max_rpm <= p.max_rpm
                          and 50 <= req.watchdog_ms <= p.watchdog_ms
                          and p.reversal_deadtime_ms <= req.reversal_deadtime_ms <= 1000
                          and req.stall_timeout_ms == p.stall_timeout_ms
                          and all(0 <= v <= limit for gains, limit in (
                              (req.pid_kp, 10), (req.pid_ki, 20), (req.pid_kd, 2), (req.pid_ff, 5))
                                  for v in gains)
                          and all(bit in (0, 1) for bit in req.motor_invert)
                          and tuple(req.encoder_ppr) == p.encoder_ppr):
                    res.accepted = False
                    res.reject_reason = McuConfig.Response.REJECT_INVALID_RANGE
                else:
                    self._deadtime_ms = req.reversal_deadtime_ms
                    self._stall_ms = req.stall_timeout_ms
                    self._config_rev += 1
                    if req.operation != McuConfig.Request.OP_STAGE_RAM:
                        self._config_gen += 1
                    self._persisted = req.operation != McuConfig.Request.OP_STAGE_RAM and not self._external_physics
                    self._ppr = [float(x) for x in req.encoder_ppr]
                    self._invert = [int(x) for x in req.motor_invert]
                    self._pid_kp = [float(x) for x in req.pid_kp]
                    self._pid_ki = [float(x) for x in req.pid_ki]
                    self._pid_kd = [float(x) for x in req.pid_kd]
                    self._pid_ff = [float(x) for x in req.pid_ff]
                    self._max_duty = int(req.max_duty_pct)
                    self._max_rpm = float(req.max_rpm)
                    self._watchdog_ms = int(req.watchdog_ms)
                    res.accepted = True
                    res.reject_reason = McuConfig.Response.REJECT_NONE
            else:
                res.accepted = True
                res.reject_reason = McuConfig.Response.REJECT_NONE
            res.request_id = req.request_id
            res.config_rev = self._config_rev
            res.config_generation = self._config_gen
            res.persisted = self._persisted
            res.encoder_ppr = list(self._ppr)
            res.motor_invert = list(self._invert)
            res.pid_kp = list(self._pid_kp)
            res.pid_ki = list(self._pid_ki)
            res.pid_kd = list(self._pid_kd)
            res.pid_ff = list(self._pid_ff)
            res.max_duty_pct = self._max_duty
            res.max_rpm = self._max_rpm
            res.watchdog_ms = self._watchdog_ms
            res.reversal_deadtime_ms = self._deadtime_ms
            res.stall_timeout_ms = self._stall_ms
        return res

    def _on_wheel_test(self, req: McuWheelTest.Request, res: McuWheelTest.Response) -> McuWheelTest.Response:
        res.accepted = False
        res.reject_reason = McuWheelTest.Response.REJECT_INVALID_ARGS
        res.state = self._state
        res.request_id = req.request_id
        return res

    def _on_cmd(self, msg: WheelCommand) -> None:
        with self._lock:
            if msg.mode == WheelCommand.MODE_STOP_LATCH:
                self._state = WheelState.STATE_FAULT if self._faults else WheelState.STATE_STOP_LATCHED
                self._owner = WheelCommand.OWNER_NONE
                self._session_id = 0
                self._target_rpm = [0.0, 0.0, 0.0, 0.0]
                return
            if self._state not in {WheelState.STATE_ARMED_IDLE, WheelState.STATE_ACTIVE_DUTY, WheelState.STATE_ACTIVE_RPM}:
                return
            now_ms = self._now_us() // 1000
            if (msg.session_id != self._session_id or msg.seq <= self._last_seq
                    or msg.owner_id != self._owner or not self._session_id):
                return
            if msg.mode == WheelCommand.MODE_DISARM_NEUTRAL:
                self._owner = WheelCommand.OWNER_NONE
                self._session_id = 0
                self._target_rpm = [0.0] * 4
                self._state = WheelState.STATE_DISARMED
                return
            if msg.lease_ms < 50 or not 0 <= now_ms - self._last_cmd_ms < self._lease_ms:
                return
            if msg.mode == WheelCommand.MODE_BENCH_DUTY:
                if self._arm_mode != McuArm.Request.MODE_ARM_BENCH_DUTY or any(
                        abs(d) > self._session_duty for d in msg.duty_pct):
                    return
            elif msg.mode == WheelCommand.MODE_VELOCITY_RPM:
                if self._arm_mode != McuArm.Request.MODE_ARM_AUTONOMY_RPM or any(
                        r != 0 and not (self._profile.motion.forward if r > 0 else self._profile.motion.reverse)[i].low <= abs(r) <= self._session_rpm
                        for i, r in enumerate(msg.target_rpm)):
                    return
            else:
                return
            self._lease_ms = min(msg.lease_ms, self._watchdog_ms)
            self._last_seq = int(msg.seq)
            self._last_cmd_ms = now_ms
            if msg.mode == WheelCommand.MODE_VELOCITY_RPM:
                self._state = WheelState.STATE_ACTIVE_RPM
                self._target_rpm = [float(x) for x in msg.target_rpm]
            elif msg.mode == WheelCommand.MODE_BENCH_DUTY:
                self._state = WheelState.STATE_ACTIVE_DUTY
                self._target_rpm = [(float(d) / 100.0) * self._max_rpm for d in msg.duty_pct]

    def _step_physics(self) -> None:
        now_m = time.monotonic()
        dt = max(1e-4, min(0.1, now_m - self._prev_t))
        self._prev_t = now_m
        now_us = self._now_us()
        now_ms = int(now_us // 1000)

        with self._lock:
            self._sample_seq += 1
            if self._state in {WheelState.STATE_ARMED_IDLE, WheelState.STATE_ACTIVE_DUTY, WheelState.STATE_ACTIVE_RPM}:
                if now_ms - self._last_cmd_ms >= self._lease_ms:
                    self._faults |= McuStatus.FAULT_WATCHDOG
                    self._owner = WheelCommand.OWNER_NONE
                    self._state = WheelState.STATE_FAULT
                    self._session_id = 0
                    self._target_rpm = [0.0, 0.0, 0.0, 0.0]

            for i in range(4):
                tgt = self._target_rpm[i] if self._state in {WheelState.STATE_ACTIVE_DUTY, WheelState.STATE_ACTIVE_RPM} else 0.0
                self._actual_rpm[i] += (tgt - self._actual_rpm[i]) * min(1.0, dt * 12.0)
                if abs(self._actual_rpm[i]) < 0.05 and abs(tgt) < 0.05:
                    self._actual_rpm[i] = 0.0
                rev_inc = abs(self._actual_rpm[i]) / 60.0 * dt
                self._counts_float[i] += rev_inc * self._ppr[i]
                self._encoder_count[i] = int(self._counts_float[i])

            vx, wz = wheel_rpm_to_twist(tuple(self._actual_rpm), wheel_diameter_m=self._wheel_d,
                                        effective_track_width_m=self._track)
            yaw_mid = self._yaw + 0.5 * wz * dt
            self._x += vx * math.cos(yaw_mid) * dt
            self._y += vx * math.sin(yaw_mid) * dt
            self._yaw = math.atan2(math.sin(self._yaw + wz * dt), math.cos(self._yaw + wz * dt))

            ws = self._wheel_message(now_us, now_ms)
            imu = ImuRaw()
            imu.mcu_stamp_us = now_us
            imu.boot_id = self._boot_id
            imu.sample_seq = self._sample_seq
            imu.imu_identity = 0x70
            imu.valid = True
            imu.accel_m_s2 = [0.0, 0.0, 9.80665]
            imu.gyro_rad_s = [0.0, 0.0, float(wz)]
            imu.temperature_c = 28.0

        self._ws_pub.publish(ws)
        self._imu_pub.publish(imu)

    def _wheel_message(self, now_us, now_ms):
        ws = WheelState()
        ws.mcu_stamp_us = now_us
        ws.boot_id = self._boot_id
        ws.sample_seq = self._sample_seq
        ws.last_cmd_seq = self._last_seq
        ws.session_id = self._session_id
        ws.config_rev = self._config_rev
        ws.state = self._state
        ws.owner_id = self._owner
        ws.fault_flags = self._faults
        ws.encoder_valid = [1, 1, 1, 1]
        ws.encoder_count = list(self._encoder_count)
        feedback = [simulated_feedback(t, r) for t, r in zip(self._target_rpm, self._actual_rpm)]
        ws.dir_estimate = [direction for direction, _ in feedback]
        ws.rpm_valid = [int(math.isfinite(r)) for _, r in feedback]
        ws.pulse_hz = [abs(r) / 60.0 * p for r, p in zip(self._actual_rpm, self._ppr)]
        ws.measured_rpm = [r for _, r in feedback]
        ws.target_rpm = list(self._target_rpm)
        duties = [round(r / self._max_rpm * self._max_duty) for r in self._target_rpm]
        if self._state == WheelState.STATE_ACTIVE_DUTY:
            duties = [round(r / self._max_rpm * 100) for r in self._target_rpm]
        ws.requested_duty_pct = duties
        ws.applied_duty_pct = duties
        ws.cmd_age_ms = max(0, min(65535, now_ms - self._last_cmd_ms))
        ws.physical_inhibit = WheelState.INHIBIT_UNKNOWN
        return ws

    def _pub_status(self) -> None:
        now_us = self._now_us()
        with self._lock:
            st = McuStatus()
            st.mcu_stamp_us = now_us
            st.boot_id = self._boot_id
            st.config_rev = self._config_rev
            st.config_generation = self._config_gen
            st.config_persisted = self._persisted
            st.ppr_calibrated = all(p >= 1.0 for p in self._ppr)
            st.motor_output_ready = self._ready()
            st.encoders_ready = st.motor_output_ready
            st.imu_ready = st.motor_output_ready
            st.imu_identity = 0 if self._external_physics else 0x70
            st.imu_address = 0 if self._external_physics else 0x68
            st.fault_flags = self._faults
            st.state = self._state
            st.owner_id = self._owner
            st.session_id = self._session_id
            st.watchdog_ms = self._watchdog_ms
            st.reversal_deadtime_ms = self._deadtime_ms
            st.max_duty_pct = self._max_duty
            st.max_rpm = self._max_rpm
            st.physical_inhibit = WheelState.INHIBIT_UNKNOWN
            st.uptime_ms = int(now_us // 1000)
        self._st_pub.publish(st)

    def _pub_scan(self) -> None:
        with self._lock:
            lx = self._x + self._laser_dx * math.cos(self._yaw)
            ly = self._y + self._laser_dx * math.sin(self._yaw)
            lyaw = self._yaw

        # IGVC 12m x 8m perimeter walls + static box (7.4..8.0, 1.2..1.8) + ramp side rails
        obstacles = [
            (7.4, 1.2, 8.0, 1.8),    # 02 STATIC BOX
            (5.5, 2.98, 8.7, 3.08),  # Ramp south edge curb/marker (keeps 2m ramp lane open)
            (5.5, 5.12, 8.7, 5.22),  # Ramp north edge curb/marker
            (0.0, 0.0, 0.15, 8.0),   # West boundary fence
            (11.85, 0.0, 12.0, 8.0), # East boundary fence
            (0.0, 0.0, 12.0, 0.15),  # South boundary fence
            (0.0, 7.85, 12.0, 8.0),  # North boundary fence
        ]

        num_rays = 360
        scan = LaserScan()
        scan.header.stamp = self.get_clock().now().to_msg()
        scan.header.frame_id = "laser"
        scan.angle_min = -math.pi
        scan.angle_max = math.pi
        scan.angle_increment = (2.0 * math.pi) / num_rays
        scan.time_increment = 0.125 / num_rays
        scan.scan_time = 0.125
        scan.range_min = 0.12
        scan.range_max = 12.0

        ranges: list[float] = []
        for idx in range(num_rays):
            ang = scan.angle_min + idx * scan.angle_increment + lyaw
            dx = math.cos(ang)
            dy = math.sin(ang)
            best = float("inf")
            for xmin, ymin, xmax, ymax in obstacles:
                d = _ray_aabb_distance(lx, ly, dx, dy, xmin, ymin, xmax, ymax)
                if d is not None and scan.range_min <= d <= scan.range_max:
                    best = min(best, d)
            ranges.append(best)
        scan.ranges = ranges
        self._scan_pub.publish(scan)


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = KarV2SimMcuNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
