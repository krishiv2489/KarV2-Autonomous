"""KarV2 base kinematics, sensor conversion, and single-authority safety supervisor."""

from __future__ import annotations

from collections import deque
import math
import threading
import time
from typing import Sequence

import rclpy
from builtin_interfaces.msg import Time as RosTime
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster, TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from karv2_interfaces.msg import (
    ImuRaw,
    McuStatus,
    SupervisorStatus,
    WheelCommand,
    WheelState,
)
from karv2_interfaces.srv import McuArm, McuConfig, McuStop, SupervisorArm

from .wheels import by_side
from .imu_timing import ImuTiming
from .arm_policy import arm_limits
from .config_loader import RobotProfileSummary, node_profile
from .motion_limits import duty_pair, resolve, supports_session
from .evidence import expected_source, usable_scan
from .kinematics import (
    GATE_REASON_CALIBRATION_INCOMPLETE,
    GATE_REASON_DISARMED,
    GATE_REASON_MCU_OFFLINE,
    GATE_REASON_OK,
    GATE_REASON_OWNER_MISMATCH,
    GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN,
    GATE_REASON_SIM_NO_ACTUATION,
    WHEEL_JOINT_NAMES,
    MonotonicMcuClock,
    SkidSteerOdometry,
    evaluate_supervisor_gate,
    process_imu_raw,
    wheel_rpm_to_twist,
)


def arm_rejection_gate(reason):
    # McuArm rejection IDs and SupervisorStatus gate IDs are different enums.
    return {
        McuArm.Response.REJECT_ALREADY_ARMED: SupervisorStatus.GATE_REASON_OWNER_MISMATCH,
        McuArm.Response.REJECT_FAULT_ACTIVE: SupervisorStatus.GATE_REASON_MCU_FAULT,
        McuArm.Response.REJECT_STOP_LATCHED: SupervisorStatus.GATE_REASON_STOP_LATCHED,
        McuArm.Response.REJECT_INVALID_LIMITS: SupervisorStatus.GATE_REASON_INVALID_LIMITS,
        McuArm.Response.REJECT_PPR_UNCALIBRATED: SupervisorStatus.GATE_REASON_CALIBRATION_INCOMPLETE,
        McuArm.Response.REJECT_CONFIG_REV_MISMATCH: SupervisorStatus.GATE_REASON_CALIBRATION_INCOMPLETE,
    }.get(reason, SupervisorStatus.GATE_REASON_MCU_NOT_READY)


def _ns_to_stamp(stamp_ns: int) -> RosTime:
    msg = RosTime()
    msg.sec = int(stamp_ns // 1_000_000_000)
    msg.nanosec = int(stamp_ns % 1_000_000_000)
    return msg


class KarV2BaseSupervisorNode(Node):
    """Single authority between ROS 2 / Nav2 and the KarV2 micro-ROS MCU."""

    def __init__(self, *, parameter_overrides: list[rclpy.Parameter] | None = None) -> None:
        super().__init__("karv2_base", parameter_overrides=parameter_overrides or [])
        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter("robot_profile", "")
        self.declare_parameter("sim_mode", False)
        self.declare_parameter("publish_odom_tf", False)
        self.declare_parameter("require_scan", True)
        self.declare_parameter("require_tf", True)
        self.declare_parameter("allow_bench_uncalibrated", True)
        self.declare_parameter("cmd_publish_hz", 20.0)
        self.declare_parameter("odom_frame_id", "odom")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("imu_frame_id", "imu_link")
        self.declare_parameter("mcu_timeout_s", 0.5)

        self._sim_mode = bool(self.get_parameter("sim_mode").value)
        self._publish_odom_tf = bool(self.get_parameter("publish_odom_tf").value)
        self._require_scan = bool(self.get_parameter("require_scan").value)
        self._require_tf = bool(self.get_parameter("require_tf").value)
        self._allow_bench_uncal = bool(self.get_parameter("allow_bench_uncalibrated").value)
        self._cmd_hz = float(self.get_parameter("cmd_publish_hz").value)
        self._odom_frame = str(self.get_parameter("odom_frame_id").value)
        self._base_frame = str(self.get_parameter("base_frame_id").value)
        self._imu_frame = str(self.get_parameter("imu_frame_id").value)
        self._mcu_timeout_s = float(self.get_parameter("mcu_timeout_s").value)

        self._profile = self._load_profile_summary()
        self._rpm_config_matches = False
        self._synced_invert = None
        self._imu_timing = ImuTiming()
        self._clock_mapper = MonotonicMcuClock()
        self._odom = SkidSteerOdometry(
            wheel_diameter_m=self._profile.wheel_diameter_m if self._profile else 0.070,
            effective_track_width_m=self._profile.effective_track_width_m if self._profile else 0.300,
            encoder_ppr=self._profile.encoder_ppr if self._profile else (0.0, 0.0, 0.0, 0.0),
            max_side_disagreement_mps=self._profile.max_side_disagreement_mps if self._profile else 0.15,
        )

        self._lock = threading.Lock()
        self._arm_lock = threading.Lock()
        self._last_wheel_state: WheelState | None = None
        self._last_wheel_mono: float | None = None
        self._last_imu_mono: float | None = None
        self._retired_boots = deque(maxlen=16)
        self._last_status: McuStatus | None = None
        self._last_status_mono: float | None = None
        self._last_scan_mono: float | None = None
        self._scan_stamp_ns = 0
        self._last_ekf_mono: float | None = None
        self._last_cmd_mono: float | None = None
        self._cmd_vx: float = 0.0
        self._cmd_wz: float = 0.0
        self._actual_vx: float = 0.0
        self._actual_wz: float = 0.0
        self._roll_rad: float = 0.0
        self._pitch_rad: float = 0.0
        self._latest_imu_gz: float | None = None
        self._tilt_ok: bool = True
        self._slip_streak: int = 0
        self._slip_ok: bool = True
        self._odom_reason: str = "waiting"
        self._imu_reason: str = "waiting"
        self._gate_reason: int = GATE_REASON_DISARMED

        self._armed_by_supervisor: bool = False
        self._stop_epoch: int = 0
        self._armed_at_mono: float = 0.0
        self._autonomy_mode: bool = False
        self._owner_id: int = WheelCommand.OWNER_NONE
        self._session_id: int = 0
        self._next_session_seed: int = int(time.time()) & 0x7FFFFFFF
        self._cmd_seq: int = 0
        self._synced_config_rev: int | None = None
        self._config_sync_inflight: bool = False
        self._session_max_duty: int = self._profile.max_duty_pct
        self._session_max_rpm: float = self._profile.max_rpm
        self._physical_inhibit: int = 0

        # TF2 observer for readiness verification
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_odom_tf else None

        # Publishers
        self._imu_pub = self.create_publisher(Imu, "/imu/data_raw", 20)
        self._odom_pub = self.create_publisher(Odometry, "/wheel/odom", 20)
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 20)
        self._cmd_pub = self.create_publisher(WheelCommand, "/karv2/mcu/wheel_command", 10)
        self._sup_pub = self.create_publisher(SupervisorStatus, "/karv2/supervisor/status", 10)
        self._diag_pub = self.create_publisher(DiagnosticArray, "/diagnostics", 10)

        # Subscriptions
        self.create_subscription(
            WheelState, "/karv2/mcu/wheel_state", self._on_wheel_state, qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            ImuRaw, "/karv2/mcu/imu", self._on_imu_raw, qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            McuStatus, "/karv2/mcu/status", self._on_mcu_status, 10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            LaserScan, "/scan", self._on_scan, qos_profile_sensor_data,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Odometry, "/odometry/filtered", self._on_ekf_odom, 10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Twist, "/cmd_vel_safe", self._on_cmd_vel_safe, 10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Twist, "/karv2/cmd_vel_manual", self._on_cmd_vel_manual, 10,
            callback_group=self._cb_group,
        )

        # MCU Service Clients
        self._mcu_arm_cli = self.create_client(McuArm, "/karv2/mcu/arm", callback_group=self._cb_group)
        self._mcu_stop_cli = self.create_client(McuStop, "/karv2/mcu/stop", callback_group=self._cb_group)
        self._mcu_cfg_cli = self.create_client(McuConfig, "/karv2/mcu/config", callback_group=self._cb_group)
        self._req_id: int = 0

        # Supervisor Services
        self.create_service(
            SupervisorArm, "/karv2/supervisor/arm", self._on_supervisor_arm,
            callback_group=self._cb_group,
        )
        self.create_service(
            Trigger, "/karv2/supervisor/stop", self._on_supervisor_stop,
            callback_group=self._cb_group,
        )

        # Timers
        self._cmd_timer = self.create_timer(
            1.0 / max(5.0, self._cmd_hz), self._control_loop_tick, callback_group=self._cb_group
        )
        self._diag_timer = self.create_timer(1.0, self._publish_diagnostics, callback_group=self._cb_group)

        self.get_logger().info(
            f"KarV2 base supervisor started (DISARMED, sim_mode={self._sim_mode}, "
            f"publish_odom_tf={self._publish_odom_tf})"
        )

    def _load_profile_summary(self) -> RobotProfileSummary:
        return node_profile(str(self.get_parameter("robot_profile").value).strip(), simulated=self._sim_mode)

    def _next_req_id(self) -> int:
        self._req_id += 1
        return self._req_id

    def _next_session_id(self) -> int:
        self._next_session_seed += 1
        if self._next_session_seed <= 0:
            self._next_session_seed = 1
        return self._next_session_seed

    def _on_scan(self, msg: LaserScan) -> None:
        with self._lock:
            now_ns = self.get_clock().now().nanoseconds
            if not usable_scan(msg, now_ns, self._scan_stamp_ns, self._profile.scan_timeout_s):
                # Drop malformed packets. Never renew the previous observation.
                return
            self._scan_stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            self._last_scan_mono = time.monotonic() - (now_ns - self._scan_stamp_ns) / 1e9

    def _on_ekf_odom(self, _: Odometry) -> None:
        with self._lock:
            self._last_ekf_mono = time.monotonic()

    def _on_cmd_vel_safe(self, msg: Twist) -> None:
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)
        with self._lock:
            if not self._armed_by_supervisor or not self._autonomy_mode:
                return
            if not math.isfinite(vx) or not math.isfinite(wz):
                self.get_logger().warn("Rejecting non-finite Twist on /cmd_vel_safe; forcing zero")
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
                self._last_cmd_mono = None
                return
            self._cmd_vx = vx
            self._cmd_wz = wz
            self._last_cmd_mono = time.monotonic()

    def _on_cmd_vel_manual(self, msg: Twist) -> None:
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)
        with self._lock:
            if not self._armed_by_supervisor or self._autonomy_mode:
                return
            if not math.isfinite(vx) or not math.isfinite(wz):
                self.get_logger().warn("Rejecting non-finite Twist on /karv2/cmd_vel_manual; forcing zero")
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
                self._last_cmd_mono = None
                return
            self._cmd_vx = vx
            self._cmd_wz = wz
            self._last_cmd_mono = time.monotonic()

    def _on_mcu_status(self, msg: McuStatus) -> None:
        need_cfg_sync = False
        with self._lock:
            if msg.boot_id in self._retired_boots or not msg.mcu_stamp_us:
                return
            previous = self._last_status
            if previous and previous.boot_id != msg.boot_id:
                self._retired_boots.append(previous.boot_id)
            if (previous and previous.boot_id == msg.boot_id and
                    msg.mcu_stamp_us <= previous.mcu_stamp_us):
                return
            if previous is None or previous.boot_id != msg.boot_id or previous.config_rev != msg.config_rev:
                # Never carry motion authority or freshness across controllers or configurations.
                self._stop_epoch += 1
                self._armed_by_supervisor = self._autonomy_mode = False
                self._owner_id = WheelCommand.OWNER_NONE
                self._session_id = 0
                self._last_cmd_mono = self._last_wheel_mono = self._last_imu_mono = None
                self._cmd_vx = self._cmd_wz = 0.0
                self._last_wheel_state = self._latest_imu_gz = None
                self._odom_reason = self._imu_reason = "waiting"
                self._synced_config_rev = None
                self._synced_invert = None
                self._rpm_config_matches = False
            self._last_status = msg
            self._last_status_mono = time.monotonic()
            if msg.state in {
                WheelState.STATE_STOP_LATCHED,
                WheelState.STATE_FAULT,
            } and self._armed_by_supervisor and msg.session_id == 0:
                self.get_logger().warn(f"Disarming supervisor due to MCU latch/fault state={msg.state}")
                self._armed_by_supervisor = False
                self._session_id = 0
            elif (
                msg.state == WheelState.STATE_DISARMED
                and self._armed_by_supervisor
                and msg.session_id == 0
                and (time.monotonic() - self._armed_at_mono) > 0.6
            ):
                self.get_logger().warn("Disarming supervisor: MCU reported DISARMED (session_id=0)")
                self._armed_by_supervisor = False
                self._session_id = 0
            if (self._synced_config_rev != int(msg.config_rev)) and not self._config_sync_inflight:
                self._config_sync_inflight = True
                need_cfg_sync = True
        if need_cfg_sync:
            self._sync_mcu_config_async(msg.boot_id)

    def _sync_mcu_config_async(self, boot_id: int) -> None:
        if not self._mcu_cfg_cli.service_is_ready():
            with self._lock:
                self._config_sync_inflight = False
            return
        req = McuConfig.Request(operation=McuConfig.Request.OP_READ, request_id=self._next_req_id())
        fut = self._mcu_cfg_cli.call_async(req)

        def _done(f) -> None:
            try:
                res = f.result()
                if res is not None and res.accepted:
                    with self._lock:
                        if (self._last_status is None or self._last_status.boot_id != boot_id
                                or res.config_rev != self._last_status.config_rev):
                            return
                        self._synced_invert = tuple(res.motor_invert)
                        self._odom.encoder_ppr = tuple(float(x) for x in res.encoder_ppr)
                        self._rpm_config_matches = (
                            res.stall_timeout_ms == self._profile.stall_timeout_ms and
                            all(math.isclose(a, b, rel_tol=1e-6) for a, b in
                                zip(self._odom.encoder_ppr, self._profile.encoder_ppr)))
                        self._synced_config_rev = int(res.config_rev)
            except Exception:
                pass
            finally:
                with self._lock:
                    self._config_sync_inflight = False

        fut.add_done_callback(_done)

    def _on_imu_raw(self, msg: ImuRaw) -> None:
        received = time.monotonic_ns() // 1000
        host_now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            if self._last_status is None or self._last_status.boot_id != msg.boot_id:
                return
            stamp_ns = self._clock_mapper.stamp_ns(int(msg.boot_id), int(msg.mcu_stamp_us), host_now_ns, stream="imu")
            if stamp_ns is None:
                self._imu_timing.add(msg, received, 0)
                return
            # Keep conversion and freshness updates ordered across reentrant callbacks.
            prof = self._profile
            res = process_imu_raw(
                valid=bool(msg.valid),
                accel_m_s2=(float(msg.accel_m_s2[0]), float(msg.accel_m_s2[1]), float(msg.accel_m_s2[2])),
                gyro_rad_s=(float(msg.gyro_rad_s[0]), float(msg.gyro_rad_s[1]), float(msg.gyro_rad_s[2])),
                gyro_bias_rad_s=prof.gyro_bias_rad_s if prof else (0.0, 0.0, 0.0),
                accel_bias_m_s2=prof.accel_bias_m_s2 if prof else (0.0, 0.0, 0.0),
                gyro_variance=prof.gyro_variance_rad2_s2 if prof else 0.0025,
                accel_variance=prof.accel_variance_m2_s4 if prof else 0.04,
                max_tilt_roll_deg=prof.max_tilt_roll_deg if prof else 18.0,
                max_tilt_pitch_deg=prof.max_tilt_pitch_deg if prof else 20.0,
                imu_rpy_rad=prof.imu_rpy_rad if prof else (0.0, 0.0, 0.0),
            )
            if not res.available:
                self._last_imu_mono = self._latest_imu_gz = None
            self._imu_timing.add(msg, received, time.monotonic_ns() // 1000 if res.available else 0)
            self._imu_reason = res.reason
            if res.available:
                self._last_imu_mono = time.monotonic()
                self._roll_rad = res.roll_rad
                self._pitch_rad = res.pitch_rad
                self._tilt_ok = res.tilt_ok
                self._latest_imu_gz = res.base_wz_rad_s

        if res.available:
            out = Imu()
            out.header.stamp = _ns_to_stamp(stamp_ns)
            out.header.frame_id = self._imu_frame
            out.orientation.x, out.orientation.y, out.orientation.z, out.orientation.w = res.orientation_xyzw
            out.orientation_covariance = list(res.orientation_covariance)
            out.angular_velocity.x, out.angular_velocity.y, out.angular_velocity.z = res.angular_velocity
            out.angular_velocity_covariance = list(res.angular_velocity_covariance)
            out.linear_acceleration.x, out.linear_acceleration.y, out.linear_acceleration.z = res.linear_acceleration
            out.linear_acceleration_covariance = list(res.linear_acceleration_covariance)
            self._imu_pub.publish(out)

    def _on_wheel_state(self, msg: WheelState) -> None:
        host_now_ns = self.get_clock().now().nanoseconds
        with self._lock:
            if (self._last_status is None or self._last_status.boot_id != msg.boot_id
                    or self._last_status.config_rev != msg.config_rev):
                return
            stamp_ns = self._clock_mapper.stamp_ns(int(msg.boot_id), int(msg.mcu_stamp_us), host_now_ns, stream="wheel")
            if stamp_ns is None:
                return
            self._last_wheel_state = msg
            self._last_wheel_mono = time.monotonic()
            imu_gz = self._latest_imu_gz

            odom_res = self._odom.update(
                boot_id=int(msg.boot_id),
                mcu_stamp_us=int(msg.mcu_stamp_us),
                encoder_valid=tuple(int(x) for x in msg.encoder_valid),
                dir_estimate=tuple(int(x) for x in msg.dir_estimate),
                encoder_count=tuple(int(x) for x in msg.encoder_count),
                imu_gz_rad_s=imu_gz,
            )
            self._odom_reason = odom_res.reason
            if odom_res.available:
                self._actual_vx = odom_res.vx_mps
                self._actual_wz = odom_res.vyaw_rad_s
                if odom_res.slip_detected:
                    self._slip_streak += 1
                else:
                    self._slip_streak = 0
                self._slip_ok = (self._slip_streak < 12)
            else:
                if all(bool(msg.rpm_valid[i]) for i in range(4)):
                    vx, wz = wheel_rpm_to_twist(
                        tuple(float(x) for x in msg.measured_rpm),
                        wheel_diameter_m=self._odom.wheel_diameter_m,
                        effective_track_width_m=self._odom.effective_track_width_m,
                    )
                    self._actual_vx = vx
                    self._actual_wz = wz

        if odom_res.available:
            stamp = _ns_to_stamp(stamp_ns)
            odom_msg = Odometry()
            odom_msg.header.stamp = stamp
            odom_msg.header.frame_id = self._odom_frame
            odom_msg.child_frame_id = self._base_frame
            odom_msg.pose.pose.position.x = odom_res.x_m
            odom_msg.pose.pose.position.y = odom_res.y_m
            odom_msg.pose.pose.position.z = 0.0
            qx, qy, qz, qw = odom_res.orientation_xyzw
            odom_msg.pose.pose.orientation.x = qx
            odom_msg.pose.pose.orientation.y = qy
            odom_msg.pose.pose.orientation.z = qz
            odom_msg.pose.pose.orientation.w = qw
            odom_msg.pose.covariance = list(odom_res.pose_covariance)
            odom_msg.twist.twist.linear.x = odom_res.vx_mps
            odom_msg.twist.twist.linear.y = 0.0
            odom_msg.twist.twist.angular.z = odom_res.vyaw_rad_s
            odom_msg.twist.covariance = list(odom_res.twist_covariance)
            self._odom_pub.publish(odom_msg)

            js = JointState()
            js.header.stamp = stamp
            js.name = list(WHEEL_JOINT_NAMES)
            js.position = list(odom_res.wheel_angles_rad)
            js.velocity = list(odom_res.wheel_velocities_rad_s)
            self._joint_pub.publish(js)

            if self._tf_broadcaster is not None:
                tf_msg = TransformStamped()
                tf_msg.header.stamp = stamp
                tf_msg.header.frame_id = self._odom_frame
                tf_msg.child_frame_id = self._base_frame
                tf_msg.transform.translation.x = odom_res.x_m
                tf_msg.transform.translation.y = odom_res.y_m
                tf_msg.transform.translation.z = 0.0
                tf_msg.transform.rotation.x = qx
                tf_msg.transform.rotation.y = qy
                tf_msg.transform.rotation.z = qz
                tf_msg.transform.rotation.w = qw
                self._tf_broadcaster.sendTransform(tf_msg)

    def _is_tf_ready(self) -> bool:
        try:
            self._tf_buffer.lookup_transform(self._odom_frame, self._base_frame, rclpy.time.Time())
            return True
        except TransformException:
            return False

    def _call_sync(self, client, request, timeout_s: float = 1.5):
        if not client.wait_for_service(timeout_sec=0.5):
            return None
        done = threading.Event()
        holder: dict[str, object] = {}
        future = client.call_async(request)

        def _on_done(fut) -> None:
            try:
                holder["res"] = fut.result()
            except Exception as exc:
                holder["err"] = exc
            done.set()

        future.add_done_callback(_on_done)
        if not done.wait(timeout=timeout_s):
            return None
        return holder.get("res")

    def _on_supervisor_stop(self, _: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        with self._lock:
            self._stop_epoch += 1
            self._armed_by_supervisor = False
            self._autonomy_mode = False
            self._owner_id = WheelCommand.OWNER_NONE
            self._cmd_vx = 0.0
            self._cmd_wz = 0.0
            self._session_id = 0
        self._publish_stop_command()
        req = McuStop.Request(request_id=self._next_req_id(), latch_stop=True, clear_latch_and_fault=False)
        res = self._call_sync(self._mcu_stop_cli, req, timeout_s=1.0)
        response.success = res is not None and bool(res.accepted)
        response.message = "STOP requested and latched on MCU" if response.success else "STOP command published; MCU stop ack timed out"
        return response

    def _on_supervisor_arm(
        self, req: SupervisorArm.Request, res: SupervisorArm.Response
    ) -> SupervisorArm.Response:
        with self._arm_lock:
            if req.action not in {
                SupervisorArm.Request.ACTION_DISARM,
                SupervisorArm.Request.ACTION_ARM_BENCH_DUTY,
                SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM,
                SupervisorArm.Request.ACTION_STOP_LATCH,
                SupervisorArm.Request.ACTION_CLEAR_LATCH_AND_FAULT,
            }:
                res.accepted = False
                res.gate_reason = GATE_REASON_OWNER_MISMATCH
                res.mcu_state = WheelState.STATE_DISARMED
                res.session_id = 0
                return res

            if req.action == SupervisorArm.Request.ACTION_STOP_LATCH:
                with self._lock:
                    self._stop_epoch += 1
                    self._armed_by_supervisor = False
                    self._session_id = 0
                    self._cmd_vx = 0.0
                    self._cmd_wz = 0.0
                self._publish_stop_command()
                s_req = McuStop.Request(request_id=self._next_req_id(), latch_stop=True, clear_latch_and_fault=False)
                s_res = self._call_sync(self._mcu_stop_cli, s_req)
                res.accepted = s_res is not None and bool(s_res.accepted)
                res.gate_reason = GATE_REASON_OK if res.accepted else GATE_REASON_MCU_OFFLINE
                res.mcu_state = s_res.state if s_res else WheelState.STATE_DISARMED
                res.session_id = 0
                return res

            if req.action == SupervisorArm.Request.ACTION_DISARM:
                with self._lock:
                    self._stop_epoch += 1
                    self._armed_by_supervisor = False
                    self._session_id = 0
                    self._cmd_vx = 0.0
                    self._cmd_wz = 0.0
                s_req = McuStop.Request(request_id=self._next_req_id(), latch_stop=False, clear_latch_and_fault=False)
                s_res = self._call_sync(self._mcu_stop_cli, s_req)
                res.accepted = s_res is not None and bool(s_res.accepted)
                res.gate_reason = GATE_REASON_OK if res.accepted else GATE_REASON_MCU_OFFLINE
                res.mcu_state = s_res.state if s_res else WheelState.STATE_DISARMED
                res.session_id = 0
                return res

            if req.action == SupervisorArm.Request.ACTION_CLEAR_LATCH_AND_FAULT:
                with self._lock:
                    self._stop_epoch += 1
                    self._armed_by_supervisor = False
                    self._autonomy_mode = False
                    self._owner_id = WheelCommand.OWNER_NONE
                    self._session_id = 0
                    self._cmd_vx = self._cmd_wz = 0.0
                    self._last_cmd_mono = None
                s_req = McuStop.Request(request_id=self._next_req_id(), latch_stop=False, clear_latch_and_fault=True)
                s_res = self._call_sync(self._mcu_stop_cli, s_req)
                res.accepted = s_res is not None and bool(s_res.accepted)
                res.gate_reason = GATE_REASON_OK if res.accepted else GATE_REASON_MCU_OFFLINE
                res.mcu_state = s_res.state if s_res else WheelState.STATE_FAULT
                res.session_id = 0
                return res

            with self._lock:
                epoch_before = self._stop_epoch
                status = self._last_status
                status_mono = self._last_status_mono
                direction_ok = (status is not None and self._synced_config_rev == status.config_rev
                                and self._synced_invert == self._profile.motor_invert)
                rpm_matches = self._rpm_config_matches
            now_m = time.monotonic()
            if (status is None or not expected_source(status.boot_id, self._sim_mode)
                    or status_mono is None or (now_m - status_mono) > max(self._mcu_timeout_s, 1.0)):
                res.accepted = False
                res.gate_reason = GATE_REASON_MCU_OFFLINE
                res.mcu_state = WheelState.STATE_DISARMED
                res.session_id = 0
                return res

            # Check locally before allocating a session or forwarding to the MCU.
            limits = arm_limits(
                req.max_duty_pct, req.max_rpm,
                mcu_duty=status.max_duty_pct, mcu_rpm=status.max_rpm,
                profile_duty=self._profile.max_duty_pct,
                profile_rpm=self._profile.max_rpm,
            )
            if limits is None:
                res.accepted = False
                res.gate_reason = SupervisorStatus.GATE_REASON_INVALID_LIMITS
                res.mcu_state = status.state
                res.session_id = 0
                return res
            duty, rpm = limits
            autonomy = req.action == SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM
            if not direction_ok or (autonomy and (
                    not status.ppr_calibrated or not self._profile.motion or not rpm_matches)):
                res.accepted = False
                res.gate_reason = GATE_REASON_CALIBRATION_INCOMPLETE
                res.mcu_state = status.state
                res.session_id = 0
                return res
            if autonomy and not supports_session(self._profile.motion, duty, rpm):
                res.accepted = False
                res.gate_reason = SupervisorStatus.GATE_REASON_INVALID_LIMITS
                res.mcu_state = status.state
                res.session_id = 0
                return res
            # Every live motion authority requires an independently observed
            # released inhibit/cutoff path. The MCU's GPIO23 command alone is
            # not proof of physical readiness. Simulation has no actuator and
            # is the only intentional bypass. In particular, do not let a
            # normal manual arm reach the MCU when GPIO4 is UNKNOWN: the MCU
            # must remain fail-closed, and the operator needs an explicit
            # blocker instead of a later FAULT_INHIBIT_TRIP.
            physical_inhibit = int(getattr(status, "physical_inhibit", 0))
            if not self._sim_mode and physical_inhibit != 2:
                res.accepted = False
                res.gate_reason = GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN
                res.mcu_state = status.state
                res.session_id = 0
                return res

            session_id = self._next_session_id()
            arm_mode = McuArm.Request.MODE_ARM_AUTONOMY_RPM if autonomy else McuArm.Request.MODE_ARM_BENCH_DUTY
            arm_req = McuArm.Request(
                request_id=self._next_req_id(),
                mode=arm_mode,
                owner_id=req.owner_id,
                session_id=session_id,
                expected_config_rev=status.config_rev,
                max_duty_pct=duty,
                max_rpm=rpm,
            )
            arm_res = self._call_sync(self._mcu_arm_cli, arm_req)
            if arm_res is None or not arm_res.accepted:
                res.accepted = False
                res.gate_reason = GATE_REASON_MCU_OFFLINE if arm_res is None else arm_rejection_gate(arm_res.reject_reason)
                res.mcu_state = arm_res.state if arm_res else status.state
                res.session_id = 0
                return res

            with self._lock:
                if (self._stop_epoch != epoch_before or arm_res.boot_id != status.boot_id
                        or self._last_status is None or self._last_status.boot_id != status.boot_id
                        or arm_res.active_session_id != session_id or arm_res.owner_id != req.owner_id
                        or arm_res.config_rev != status.config_rev or arm_res.request_id != arm_req.request_id
                        or arm_res.state != WheelState.STATE_ARMED_IDLE):
                    self._armed_by_supervisor = False
                    self._session_id = 0
                    stop_raced = True
                else:
                    stop_raced = False
                    self._armed_by_supervisor = True
                    self._armed_at_mono = time.monotonic()
                    self._autonomy_mode = autonomy
                    self._owner_id = int(req.owner_id)
                    self._session_id = int(arm_res.active_session_id)
                    if self._last_status is not None:
                        self._last_status.state = arm_res.state
                        self._last_status.session_id = int(arm_res.active_session_id)
                    self._cmd_seq = 0
                    self._cmd_vx = 0.0
                    self._cmd_wz = 0.0
                    self._last_cmd_mono = time.monotonic()
                    self._session_max_duty = duty
                    self._session_max_rpm = rpm
            if stop_raced:
                self._publish_stop_command()
                self._call_sync(
                    self._mcu_stop_cli,
                    McuStop.Request(request_id=self._next_req_id(), latch_stop=True, clear_latch_and_fault=False),
                    timeout_s=0.5,
                )
                res.accepted = False
                res.gate_reason = GATE_REASON_DISARMED
                res.mcu_state = WheelState.STATE_STOP_LATCHED
                res.session_id = 0
                return res
            self.get_logger().info(
                f"Supervisor ARMED (autonomy={autonomy}, owner={req.owner_id}, session={arm_res.active_session_id})"
            )
            # The MCU watchdog starts when ARM is accepted.  Publish a
            # stationary, session-bearing command before returning from the
            # service so a transient executor/DDS scheduling delay cannot
            # expire the newly-created session before the periodic command
            # loop refreshes it.  This is not a motion-gate bypass: the
            # command carries zero velocity/duty and the next control tick
            # still evaluates every autonomous safety gate before publishing
            # any nonzero command.  Holding _lock through publish also keeps
            # a concurrent STOP ordered after this harmless keepalive.
            self._publish_zero_session_keepalive()

            res.accepted = True
            res.gate_reason = GATE_REASON_OK
            res.mcu_state = arm_res.state
            res.session_id = int(arm_res.active_session_id)
            return res

    def _publish_stop_command(self) -> None:
        cmd = WheelCommand()
        cmd.host_stamp_ns = time.monotonic_ns()
        cmd.session_id = 0
        cmd.seq = 0
        cmd.lease_ms = 100
        cmd.mode = WheelCommand.MODE_STOP_LATCH
        cmd.owner_id = WheelCommand.OWNER_NONE
        cmd.duty_pct = [0, 0, 0, 0]
        cmd.target_rpm = [0.0, 0.0, 0.0, 0.0]
        self._cmd_pub.publish(cmd)

    def _publish_zero_session_keepalive(self) -> None:
        """Refresh a just-armed MCU session with a stationary command."""
        with self._lock:
            if not self._armed_by_supervisor or self._session_id <= 0:
                return
            prof = self._profile
            self._cmd_seq += 1
            cmd = WheelCommand()
            cmd.host_stamp_ns = time.monotonic_ns()
            cmd.session_id = self._session_id
            cmd.seq = self._cmd_seq
            cmd.lease_ms = int(prof.watchdog_ms if prof else 300)
            cmd.owner_id = self._owner_id
            if self._autonomy_mode:
                cmd.mode = WheelCommand.MODE_VELOCITY_RPM
                cmd.target_rpm = [0.0, 0.0, 0.0, 0.0]
                cmd.duty_pct = [0, 0, 0, 0]
            else:
                cmd.mode = WheelCommand.MODE_BENCH_DUTY
                cmd.duty_pct = [0, 0, 0, 0]
                cmd.target_rpm = [0.0, 0.0, 0.0, 0.0]
            self._last_cmd_mono = time.monotonic()
            self._cmd_pub.publish(cmd)

    def _control_loop_tick(self) -> None:
        now_m = time.monotonic()
        tf_ready = self._is_tf_ready() if self._require_tf else True

        with self._lock:
            prof = self._profile
            status = self._last_status
            wheel_fresh = self._last_wheel_mono is not None and (now_m - self._last_wheel_mono) <= self._mcu_timeout_s
            status_fresh = self._last_status_mono is not None and (now_m - self._last_status_mono) <= max(self._mcu_timeout_s, 1.0)
            mcu_connected = (status_fresh and wheel_fresh and status is not None
                             and expected_source(status.boot_id, self._sim_mode))
            imu_fresh = self._last_imu_mono is not None and (now_m - self._last_imu_mono) <= (prof.imu_timeout_s if prof else 0.35)
            odom_fresh = wheel_fresh and (self._odom_reason in {"ok", "baseline_initialized"})
            scan_fresh = self._last_scan_mono is not None and (now_m - self._last_scan_mono) <= (prof.scan_timeout_s if prof else 0.50)
            cmd_fresh = self._last_cmd_mono is not None and (now_m - self._last_cmd_mono) <= (prof.cmd_timeout_s if prof else 0.25)

            mcu_ready = bool(status.motor_output_ready) if status else False
            mcu_fault_flags = int(status.fault_flags) if status else 0
            mcu_stop_latched = bool(status and status.state == WheelState.STATE_STOP_LATCHED)
            cal_valid = bool(status.ppr_calibrated) if status else False
            physical_inhibit = int(status.physical_inhibit) if status and status_fresh else 0
            self._physical_inhibit = physical_inhibit

            gate = evaluate_supervisor_gate(
                armed=self._armed_by_supervisor,
                autonomy_mode=self._autonomy_mode,
                mcu_connected=mcu_connected,
                mcu_ready=mcu_ready,
                mcu_fault_flags=mcu_fault_flags,
                mcu_stop_latched=mcu_stop_latched,
                calibration_valid=cal_valid,
                odom_fresh=odom_fresh,
                imu_fresh=imu_fresh,
                scan_fresh=scan_fresh,
                tf_ready=tf_ready,
                tilt_ok=self._tilt_ok,
                slip_ok=self._slip_ok,
                cmd_fresh=cmd_fresh,
                require_scan=self._require_scan,
                require_tf=self._require_tf,
                physical_inhibit=(2 if self._sim_mode else physical_inhibit),
            )
            self._gate_reason = gate.gate_reason

            if gate.must_stop and self._armed_by_supervisor:
                self.get_logger().warn(
                    f"Supervisor gate must_stop reason={gate.gate_reason} "
                    f"(mcu={mcu_connected}, ready={mcu_ready}, cal={cal_valid}, odom={odom_fresh}:{self._odom_reason}, "
                    f"imu={imu_fresh}:{self._imu_reason}, scan={scan_fresh}, tf={tf_ready}, tilt={self._tilt_ok}, "
                    f"slip={self._slip_ok}, physical_inhibit={physical_inhibit})"
                )
                self._armed_by_supervisor = False
                self._session_id = 0
                self._cmd_vx = 0.0
                self._cmd_wz = 0.0
                publish_stop = True
                cmd_msg = None
            elif self._armed_by_supervisor and self._session_id > 0:
                publish_stop = False
                vx = self._cmd_vx if gate.allowed else 0.0
                wz = self._cmd_wz if gate.allowed else 0.0
                if not math.isfinite(vx) or not math.isfinite(wz):
                    vx = 0.0
                    wz = 0.0
                self._cmd_seq += 1
                cmd_msg = WheelCommand()
                cmd_msg.host_stamp_ns = time.monotonic_ns()
                cmd_msg.session_id = self._session_id
                cmd_msg.seq = self._cmd_seq
                cmd_msg.lease_ms = int(prof.watchdog_ms if prof else 300)
                cmd_msg.owner_id = self._owner_id
                if self._autonomy_mode:
                    cmd_msg.mode = WheelCommand.MODE_VELOCITY_RPM
                    try:
                        resolved = resolve(prof.motion, vx, wz, self._session_max_duty, self._session_max_rpm)
                        vx, wz, rpms = resolved.v, resolved.w, resolved.rpm
                    except ValueError:
                        self._gate_reason = SupervisorStatus.GATE_REASON_INVALID_LIMITS
                        vx, wz, rpms = 0.0, 0.0, (0.0,) * 4
                    cmd_msg.duty_pct = [0, 0, 0, 0]
                    cmd_msg.target_rpm = [float(x) for x in rpms]
                else:
                    cmd_msg.mode = WheelCommand.MODE_BENCH_DUTY
                    dl, dr = duty_pair(vx, wz, prof, self._session_max_duty)
                    cmd_msg.duty_pct = list(by_side(dl, dr))
                    cmd_msg.target_rpm = [0.0, 0.0, 0.0, 0.0]
            else:
                publish_stop = False
                cmd_msg = None

            sup = SupervisorStatus()
            sup.stamp_ns = time.monotonic_ns()
            sup.mcu_connected = mcu_connected
            sup.mcu_ready = mcu_ready
            sup.calibration_valid = cal_valid
            sup.odom_fresh = odom_fresh
            sup.imu_fresh = imu_fresh
            sup.scan_fresh = scan_fresh
            sup.tf_ready = tf_ready
            sup.localization_trusted = tf_ready and odom_fresh and imu_fresh
            sup.armed = self._armed_by_supervisor
            sup.mcu_state = status.state if status else WheelState.STATE_DISARMED
            sup.owner_id = self._owner_id
            sup.gate_reason = GATE_REASON_SIM_NO_ACTUATION if (self._sim_mode and not self._armed_by_supervisor) else self._gate_reason
            sup.physical_inhibit = physical_inhibit
            sup.active_session_id = self._session_id
            sup.fault_flags = mcu_fault_flags
            sup.cmd_vx_mps = float(vx) if cmd_msg is not None else 0.0
            sup.cmd_wz_rad_s = float(wz) if cmd_msg is not None else 0.0
            sup.actual_vx_mps = float(self._actual_vx)
            sup.actual_wz_rad_s = float(self._actual_wz)
            sup.roll_rad = float(self._roll_rad)
            sup.pitch_rad = float(self._pitch_rad)

        if publish_stop:
            self._publish_stop_command()
        elif cmd_msg is not None:
            self._cmd_pub.publish(cmd_msg)

        self._sup_pub.publish(sup)

    def _publish_diagnostics(self) -> None:
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()
        st = DiagnosticStatus()
        st.name = "karv2_base_supervisor"
        with self._lock:
            status = self._last_status
            gate = self._gate_reason
            odom_r = self._odom_reason
            imu_r = self._imu_reason
            armed = self._armed_by_supervisor
        if status is None:
            st.level = DiagnosticStatus.ERROR
            st.message = "MCU offline (no /karv2/mcu/status)"
        elif status.fault_flags != 0:
            st.level = DiagnosticStatus.ERROR
            st.message = f"MCU fault_flags=0x{status.fault_flags:x}"
        elif not status.ppr_calibrated:
            st.level = DiagnosticStatus.WARN
            st.message = "Wheel PPR uncalibrated; autonomy blocked"
        elif odom_r not in {"ok", "baseline_initialized"} or imu_r != "ok":
            st.level = DiagnosticStatus.WARN
            st.message = f"Sensors degraded (imu={imu_r}, odom={odom_r})"
        else:
            st.level = DiagnosticStatus.OK
            st.message = f"Healthy (sim_mode={self._sim_mode}, armed={armed})"
        st.values = [
            KeyValue(key="sim_mode", value=str(self._sim_mode)),
            KeyValue(key="armed", value=str(armed)),
            KeyValue(key="gate_reason", value=str(gate)),
            KeyValue(key="imu_status", value=imu_r),
            KeyValue(key="odom_status", value=odom_r),
        ]
        with self._lock:
            timing = self._imu_timing.report(time.monotonic_ns() // 1000)
        if status:
            for key in ("imu_error_count", "imu_publish_errors", "imu_missed_slots",
                        "imu_no_sample", "wheel_publish_errors", "status_publish_errors"):
                timing[key] = getattr(status, key)
        st.values.extend(KeyValue(key=k, value=str(v)) for k, v in timing.items())
        arr.status.append(st)
        self._diag_pub.publish(arr)


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = KarV2BaseSupervisorNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
