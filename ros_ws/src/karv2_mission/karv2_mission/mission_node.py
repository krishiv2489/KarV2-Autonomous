"""ROS 2 Jazzy Mission Manager Node driving Nav2 NavigateToPose + Base Supervisor."""

from __future__ import annotations

import math
import threading
import time
from pathlib import Path
from typing import Sequence

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from std_srvs.srv import Trigger
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from karv2_base.config_loader import load_and_validate_robot_profile, validate_mission_profile
from karv2_interfaces.msg import MissionStatus, SupervisorStatus, WheelCommand
from karv2_interfaces.srv import MissionCommand, SupervisorArm

from .mission_engine import (
    ABORT_NONE,
    ABORT_OPERATOR,
    ABORT_SELF_CHECK_FAILED,
    Checkpoint,
    EngineAction,
    MissionEngine,
    MissionObservation,
    STATE_ABORT_FAULT,
    STATE_DONE,
)


class KarV2MissionNode(Node):
    """Competition mission manager with explicit operator start and Nav2 action supervision."""

    def __init__(self, *, parameter_overrides: list[rclpy.Parameter] | None = None) -> None:
        super().__init__("karv2_mission", parameter_overrides=parameter_overrides or [])
        self._cb_group = ReentrantCallbackGroup()

        self.declare_parameter("robot_profile", "")
        self.declare_parameter("mission_profile", "")
        self.declare_parameter("sim_mode", False)
        self.declare_parameter("allow_sim_draft", False)
        self.declare_parameter("pose_cov_xy_max_m2", 0.25)
        self.declare_parameter("pose_cov_yaw_max_rad2", 0.25)
        self.declare_parameter("require_nav_lifecycle_active", True)

        self._sim_mode = bool(self.get_parameter("sim_mode").value)
        self._allow_sim_draft = bool(self.get_parameter("allow_sim_draft").value) and self._sim_mode
        self._cov_xy_max = float(self.get_parameter("pose_cov_xy_max_m2").value)
        self._cov_yaw_max = float(self.get_parameter("pose_cov_yaw_max_rad2").value)
        self._require_nav_active = bool(self.get_parameter("require_nav_lifecycle_active").value)

        rpath = str(self.get_parameter("robot_profile").value).strip()
        mpath = str(self.get_parameter("mission_profile").value).strip()
        if not mpath:
            raise RuntimeError("mission_profile parameter is required for karv2_mission_node")

        robot_summary = None
        if rpath:
            _, robot_summary = load_and_validate_robot_profile(Path(rpath))

        mission_cfg, self._profile_issues = validate_mission_profile(
            Path(mpath), require_approved_for_live=(not self._allow_sim_draft)
        )
        self._profile_approved_ok = len(self._profile_issues) == 0
        self._max_duty = robot_summary.max_duty_pct if robot_summary else 35
        self._max_rpm = robot_summary.max_rpm if robot_summary else 75.0
        self._cov_xy_max = float(mission_cfg["limits"].get("pose_cov_xy_max_m2", self._cov_xy_max))
        self._cov_yaw_max = float(mission_cfg["limits"].get("pose_cov_yaw_max_rad2", self._cov_yaw_max))

        if robot_summary is not None:
            # Mission finish checks use the profile's nominal envelope.  The
            # bounding half-extents remain conservative for a non-rectangular
            # future profile while keeping geometry single-sourced.
            half_len = max(abs(point[0]) for point in robot_summary.footprint_polygon_m)
            half_width = max(abs(point[1]) for point in robot_summary.footprint_polygon_m)
        else:
            half_len, half_width = 0.17, 0.175
        self._engine = MissionEngine(
            mission_cfg,
            allow_sim_draft=self._allow_sim_draft,
            robot_half_len_m=half_len,
            robot_half_width_m=half_width,
        )
        self._lock = threading.Lock()
        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)
        self._sup_status: SupervisorStatus | None = None
        self._sup_mono: float | None = None
        self._amcl_pose: PoseWithCovarianceStamped | None = None
        self._amcl_mono: float | None = None
        self._ekf_odom: Odometry | None = None
        self._ekf_mono: float | None = None
        self._stop_sign_confirmed: bool = False
        self._stop_sign_mono: float | None = None
        self._goal_handle = None
        self._goal_generation: int = 0
        self._nav_active: bool = not self._require_nav_active
        self._nav_active_inflight: bool = False
        self._nav_active_last_poll: float = 0.0

        self._status_pub = self.create_publisher(MissionStatus, "/karv2/mission/status", 10)
        self._speed_limit_pub = self.create_publisher(SpeedLimit, "/speed_limit", 10)
        self.create_subscription(
            SupervisorStatus, "/karv2/supervisor/status", self._on_sup_status, 10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, "/amcl_pose", self._on_amcl_pose, 10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Odometry, "/odometry/filtered", self._on_ekf_odom, 10,
            callback_group=self._cb_group,
        )
        self.create_subscription(
            Bool, "/karv2/perception/stop_sign_confirmed", self._on_stop_sign, 10,
            callback_group=self._cb_group,
        )

        self._nav_client = ActionClient(self, NavigateToPose, "navigate_to_pose", callback_group=self._cb_group)
        self._nav_active_cli = self.create_client(
            Trigger, "/lifecycle_manager_navigation/is_active", callback_group=self._cb_group
        )
        self._arm_client = self.create_client(SupervisorArm, "/karv2/supervisor/arm", callback_group=self._cb_group)
        self._stop_client = self.create_client(Trigger, "/karv2/supervisor/stop", callback_group=self._cb_group)

        self.create_service(
            MissionCommand, "/karv2/mission/command", self._on_mission_command,
            callback_group=self._cb_group,
        )
        self._timer = self.create_timer(0.1, self._tick, callback_group=self._cb_group)

        self.get_logger().info(
            f"KarV2 Mission Manager initialized (approved_ok={self._profile_approved_ok}, "
            f"allow_sim_draft={self._allow_sim_draft}, issues={self._profile_issues})"
        )

    def _on_sup_status(self, msg: SupervisorStatus) -> None:
        with self._lock:
            self._sup_status = msg
            self._sup_mono = time.monotonic()

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        with self._lock:
            self._amcl_pose = msg
            self._amcl_mono = time.monotonic()

    def _on_ekf_odom(self, msg: Odometry) -> None:
        with self._lock:
            self._ekf_odom = msg
            self._ekf_mono = time.monotonic()

    def _on_stop_sign(self, msg: Bool) -> None:
        if msg.data:
            with self._lock:
                self._stop_sign_confirmed = True
                self._stop_sign_mono = time.monotonic()

    def _build_observation(self) -> tuple[MissionObservation, float]:
        now_m = time.monotonic()
        with self._lock:
            sup = self._sup_status
            sup_fresh = sup is not None and self._sup_mono is not None and (now_m - self._sup_mono) <= 1.0
            sup_ready = bool(
                sup_fresh
                and sup.mcu_connected
                and sup.mcu_ready
                and sup.calibration_valid
                and sup.odom_fresh
                and sup.imu_fresh
                and sup.scan_fresh
                and sup.tf_ready
                and sup.fault_flags == 0
            )
            sup_armed = bool(sup_fresh and sup.armed)
            vx = float(sup.actual_vx_mps) if sup else 0.0
            wz = float(sup.actual_wz_rad_s) if sup else 0.0

            pose_trusted = False
            px, py, pyaw, cov_xy = 0.0, 0.0, 0.0, 999.0
            map_tf_pose = None
            try:
                tf_map = self._tf_buffer.lookup_transform("map", "base_footprint", rclpy.time.Time())
                t = tf_map.transform.translation
                q = tf_map.transform.rotation
                map_tf_pose = (float(t.x), float(t.y), 2.0 * math.atan2(float(q.z), float(q.w)))
            except TransformException:
                map_tf_pose = None

            ekf_fresh = self._ekf_odom is not None and self._ekf_mono is not None and (now_m - self._ekf_mono) <= 1.0
            if map_tf_pose is not None and ekf_fresh:
                # Continuous pose always comes from live map->base_footprint TF;
                # covariance comes from AMCL when available (with twist covariance health gate).
                px, py, pyaw = map_tf_pose
                tw_cov = self._ekf_odom.twist.covariance
                twist_ok = max(float(tw_cov[0]), float(tw_cov[35])) <= 1.0
                if self._amcl_pose is not None and self._amcl_mono is not None and (now_m - self._amcl_mono) <= 15.0:
                    acov = self._amcl_pose.pose.covariance
                    cov_xy = max(float(acov[0]), float(acov[7]))
                    cov_yaw = float(acov[35])
                elif self._amcl_pose is not None:
                    acov = self._amcl_pose.pose.covariance
                    cov_xy = max(float(acov[0]), float(acov[7]))
                    cov_yaw = float(acov[35])
                else:
                    cov_xy = 0.05
                    cov_yaw = 0.05
                pose_trusted = twist_ok and (cov_xy <= self._cov_xy_max and cov_yaw <= self._cov_yaw_max)

            nav_ready = self._nav_client.server_is_ready() and (
                self._nav_active if self._require_nav_active else True
            )
            stop_req = self._engine.stop_sign_trigger_mode in {"camera_vision", "both"}
            stop_ok = (
                self._stop_sign_confirmed
                and self._stop_sign_mono is not None
                and (now_m - self._stop_sign_mono) <= 10.0
            )

        obs = MissionObservation(
            now_s=now_m,
            profile_approved_ok=self._profile_approved_ok,
            supervisor_ready=sup_ready,
            supervisor_armed=sup_armed,
            nav_server_ready=nav_ready,
            pose_trusted=pose_trusted,
            pose_x_m=px,
            pose_y_m=py,
            pose_yaw_rad=pyaw,
            actual_vx_mps=vx,
            actual_wz_rad_s=wz,
            stop_sign_confirmed=stop_ok,
            stop_sign_required=stop_req,
        )
        return obs, cov_xy

    def _execute_action(self, action: EngineAction, obs: MissionObservation) -> None:
        if action.cancel_active_goal or (action.request_stop_disarm and self._engine.state == STATE_ABORT_FAULT):
            self.get_logger().warn(
                f"Mission action {action.note}: state={self._engine.state}, abort_reason={self._engine.abort_reason}, "
                f"sup_ready={obs.supervisor_ready}, sup_armed={obs.supervisor_armed}, pose_trusted={obs.pose_trusted}"
            )
        if action.cancel_active_goal:
            with self._lock:
                self._goal_generation += 1
                handle = self._goal_handle
                self._goal_handle = None
            if handle is not None:
                try:
                    handle.cancel_goal_async()
                except Exception:
                    pass

        if action.speed_limit_mps is not None:
            sl = SpeedLimit()
            sl.header.stamp = self.get_clock().now().to_msg()
            sl.header.frame_id = "map"
            sl.percentage = False
            sl.speed_limit = float(max(0.0, action.speed_limit_mps))
            self._speed_limit_pub.publish(sl)

        if action.request_stop_disarm:
            if self._stop_client.service_is_ready():
                self._stop_client.call_async(Trigger.Request())

        if action.request_arm:
            if not self._arm_client.service_is_ready():
                with self._lock:
                    act = self._engine.on_arm_result(False, obs)
                self._execute_action(act, obs)
                return
            req = SupervisorArm.Request(
                action=SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM,
                owner_id=WheelCommand.OWNER_AUTONOMY,
                max_duty_pct=int(self._max_duty),
                max_rpm=float(self._max_rpm),
            )
            fut = self._arm_client.call_async(req)
            fut.add_done_callback(self._on_arm_done)

        if action.send_goal is not None:
            self._send_nav_goal(action.send_goal)

    def _on_arm_done(self, future) -> None:
        accepted = False
        try:
            res = future.result()
            accepted = bool(res and res.accepted)
        except Exception:
            accepted = False
        obs, _ = self._build_observation()
        with self._lock:
            action = self._engine.on_arm_result(accepted, obs)
        self._execute_action(action, obs)

    def _send_nav_goal(self, cp: Checkpoint) -> None:
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = cp.x_m
        goal.pose.pose.position.y = cp.y_m
        goal.pose.pose.position.z = 0.0
        half = 0.5 * cp.yaw_rad
        goal.pose.pose.orientation.z = math.sin(half)
        goal.pose.pose.orientation.w = math.cos(half)

        with self._lock:
            self._goal_generation += 1
            gen = self._goal_generation

        fut = self._nav_client.send_goal_async(goal)
        fut.add_done_callback(lambda f, g=gen: self._on_goal_response(f, g))

    def _on_goal_response(self, future, gen: int) -> None:
        try:
            handle = future.result()
        except Exception:
            handle = None
        if handle is None or not handle.accepted:
            obs, _ = self._build_observation()
            with self._lock:
                if gen != self._goal_generation:
                    return
                act = self._engine.on_nav_result(False, obs)
            self._execute_action(act, obs)
            return
        with self._lock:
            stale = (gen != self._goal_generation) or (not self._engine.goal_inflight)
            if not stale:
                self._goal_handle = handle
        if stale:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
            return
        res_fut = handle.get_result_async()
        res_fut.add_done_callback(lambda f, g=gen: self._on_goal_result(f, g))

    def _on_goal_result(self, future, gen: int) -> None:
        succeeded = False
        try:
            wrapped = future.result()
            succeeded = (wrapped.status == GoalStatus.STATUS_SUCCEEDED)
        except Exception:
            succeeded = False
        obs, _ = self._build_observation()
        with self._lock:
            if gen != self._goal_generation:
                return
            self._goal_handle = None
            act = self._engine.on_nav_result(succeeded, obs)
        self._execute_action(act, obs)

    def _on_mission_command(
        self, req: MissionCommand.Request, res: MissionCommand.Response
    ) -> MissionCommand.Response:
        obs, _ = self._build_observation()
        if req.command == MissionCommand.Request.CMD_PREPARE:
            res.accepted = self._engine.ready_to_start(obs)
            res.mission_state = self._engine.state
            res.abort_reason = ABORT_NONE if res.accepted else ABORT_SELF_CHECK_FAILED
            return res

        if req.command == MissionCommand.Request.CMD_START:
            if not req.confirm_approved:
                res.accepted = False
                res.mission_state = self._engine.state
                res.abort_reason = ABORT_SELF_CHECK_FAILED
                return res
            with self._lock:
                ok, act = self._engine.request_start(obs)
            if ok:
                self._execute_action(act, obs)
            res.accepted = ok
            res.mission_state = self._engine.state
            res.abort_reason = self._engine.abort_reason
            return res

        if req.command == MissionCommand.Request.CMD_ABORT:
            with self._lock:
                act = self._engine.request_abort(ABORT_OPERATOR)
            self._execute_action(act, obs)
            res.accepted = True
            res.mission_state = self._engine.state
            res.abort_reason = self._engine.abort_reason
            return res

        if req.command == MissionCommand.Request.CMD_RESET:
            with self._lock:
                if self._engine.state in {STATE_DONE, STATE_ABORT_FAULT}:
                    self._engine.request_reset()
                    res.accepted = True
                else:
                    res.accepted = False
            res.mission_state = self._engine.state
            res.abort_reason = self._engine.abort_reason
            return res

        res.accepted = False
        res.mission_state = self._engine.state
        res.abort_reason = self._engine.abort_reason
        return res

    def _poll_nav_active(self, now_m: float) -> None:
        if not self._require_nav_active:
            return
        with self._lock:
            if self._nav_active_inflight:
                return
            period = 2.0 if self._nav_active else 0.25
            if (now_m - self._nav_active_last_poll) < period:
                return
            self._nav_active_last_poll = now_m
            if not self._nav_active_cli.service_is_ready():
                self._nav_active = False
                return
            self._nav_active_inflight = True
        fut = self._nav_active_cli.call_async(Trigger.Request())
        fut.add_done_callback(self._on_nav_active_resp)

    def _on_nav_active_resp(self, future) -> None:
        try:
            res = future.result()
            active = bool(res and res.success)
        except Exception:
            active = False
        with self._lock:
            self._nav_active = active
            self._nav_active_inflight = False

    def _tick(self) -> None:
        self._poll_nav_active(time.monotonic())
        obs, cov_xy = self._build_observation()
        with self._lock:
            act = self._engine.step(obs)
            st = MissionStatus()
            st.stamp_ns = time.monotonic_ns()
            st.state = self._engine.state
            st.abort_reason = self._engine.abort_reason
            st.step_index = self._engine.step_index
            st.total_steps = len(self._engine.checkpoints)
            st.mission_profile_approved = self._profile_approved_ok
            st.ready_to_start = self._engine.ready_to_start(obs)
            st.armed = obs.supervisor_armed
            st.pose_trusted = obs.pose_trusted
            st.pose_x_m = float(obs.pose_x_m)
            st.pose_y_m = float(obs.pose_y_m)
            st.pose_yaw_rad = float(obs.pose_yaw_rad)
            st.pose_cov_xy = float(cov_xy)
            st.dwell_remaining_s = float(self._engine.dwell_remaining_s(obs.now_s))
            st.elapsed_s = float(obs.now_s - self._engine.mission_start_s) if self._engine.mission_start_s else 0.0

        if act.cancel_active_goal or act.request_arm or act.request_stop_disarm or act.send_goal is not None or act.speed_limit_mps is not None:
            self._execute_action(act, obs)

        self._status_pub.publish(st)


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = KarV2MissionNode()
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
