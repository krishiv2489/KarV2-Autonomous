#!/usr/bin/env python3
"""Integration tests for SLAM Toolbox mapping lifecycle, live CLI roundtrips, and fault safety."""

from __future__ import annotations

import os
import signal
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener

from karv2_interfaces.msg import MissionStatus, SupervisorStatus, WheelState

REPO_ROOT = Path(__file__).resolve().parents[1]


def _kill_pg(proc: subprocess.Popen[str]) -> str:
    try:
        os.killpg(os.getpgid(proc.pid), signal.SIGINT)
        out, _ = proc.communicate(timeout=8)
        return out
    except Exception:
        try:
            os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass
        return proc.stdout.read() if proc.stdout else ""


def test_mapping_mode_lifecycle_and_tf_and_map() -> None:
    os.environ["ROS_DOMAIN_ID"] = "44"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    env = os.environ.copy()

    launch_proc = subprocess.Popen(
        [
            "ros2", "launch", "karv2_bringup", "karv2_bringup.launch.py",
            "mode:=mapping",
            f"robot_profile:={REPO_ROOT / 'config' / 'robot_profile.yaml'}",
            "launch_agent:=false",
            "launch_lidar:=false",
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )
    sim_proc = subprocess.Popen(
        ["ros2", "run", "karv2_base", "karv2_sim_mcu_node"],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    node = Node("karv2_mapping_tester")
    tf_buffer = Buffer()
    _tf_listener = TransformListener(tf_buffer, node)
    maps: list[OccupancyGrid] = []
    node.create_subscription(OccupancyGrid, "/map", maps.append, 10)
    lc_cli = node.create_client(GetState, "/slam_toolbox/get_state")

    try:
        deadline = time.monotonic() + 25.0
        tf_ok = False
        slam_active = False
        slam_label = "unknown"
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if not slam_active and lc_cli.service_is_ready():
                fut = lc_cli.call_async(GetState.Request())
                t0 = time.monotonic()
                while not fut.done() and time.monotonic() < t0 + 1.5:
                    rclpy.spin_once(node, timeout_sec=0.05)
                if fut.done() and fut.result() is not None:
                    st = fut.result().current_state
                    slam_label = f"{st.label} [{st.id}]"
                    slam_active = (st.id == 3)
            try:
                tf_buffer.lookup_transform("map", "laser", rclpy.time.Time())
                tf_ok = True
            except Exception:
                tf_ok = False
            if slam_active and tf_ok and len(maps) >= 1:
                break

        assert slam_active, f"slam_toolbox failed to activate: {slam_label}"
        assert tf_ok, "Mapping TF chain map -> odom -> base_footprint -> base_link -> laser failed"
        assert len(maps) >= 1 and maps[-1].info.width > 0
        print(f"PASS: mode:=mapping verified! slam_toolbox='{slam_label}', map={maps[-1].info.width}x{maps[-1].info.height}, TF=OK")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _kill_pg(sim_proc)
        _kill_pg(launch_proc)


def test_cli_roundtrips_nan_rejection_and_clear_latch() -> None:
    os.environ["ROS_DOMAIN_ID"] = "44"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    os.environ["KARV2_REPO_ROOT"] = str(REPO_ROOT)
    env = os.environ.copy()

    proc = subprocess.Popen(
        [
            "ros2", "launch", "karv2_bringup", "karv2_bringup.launch.py",
            "mode:=sim",
            f"robot_profile:={REPO_ROOT / 'config' / 'robot_profile.yaml'}",
            f"mission_profile:={REPO_ROOT / 'config' / 'mission_igvc_draft.yaml'}",
            f"map_yaml:={REPO_ROOT / 'maps' / 'igvc_draft_sim.yaml'}",
            "allow_sim_draft:=true",
        ],
        env=env,
        stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT,
        text=True,
        preexec_fn=os.setsid,
    )

    rclpy.init()
    node = Node("karv2_fault_cli_tester")
    sup_list: list[SupervisorStatus] = []
    mis_list: list[MissionStatus] = []
    node.create_subscription(SupervisorStatus, "/karv2/supervisor/status", sup_list.append, 10)
    node.create_subscription(MissionStatus, "/karv2/mission/status", mis_list.append, 10)
    cmd_pub = node.create_publisher(Twist, "/cmd_vel_safe", 10)

    try:
        deadline = time.monotonic() + 35.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if mis_list and mis_list[-1].ready_to_start:
                break
        assert mis_list and mis_list[-1].ready_to_start

        # 1. CLI status & mission status & mission start
        st_out = subprocess.check_output(["ros2", "run", "karv2_tools", "karv2", "status"], env=env, text=True, timeout=10)
        assert '"mcu_online": true' in st_out

        ms_out = subprocess.check_output(["ros2", "run", "karv2_tools", "karv2", "mission", "status"], env=env, text=True, timeout=10)
        assert '"ready_to_start": true' in ms_out

        start_out = subprocess.check_output(
            ["ros2", "run", "karv2_tools", "karv2", "mission", "start", "--confirm"], env=env, text=True, timeout=10
        )
        assert '"accepted": true' in start_out

        # Wait until armed
        t0 = time.monotonic()
        while time.monotonic() < t0 + 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if sup_list and sup_list[-1].armed:
                break
        assert sup_list and sup_list[-1].armed

        # 2. CLI stop -> STOP_LATCHED (aborts Nav2 goal so collision_monitor goes idle), then CLI clear -> DISARMED
        stop_out = subprocess.check_output(["ros2", "run", "karv2_tools", "karv2", "stop"], env=env, text=True, timeout=10)
        assert '"stop_requested": true' in stop_out

        t1 = time.monotonic()
        while time.monotonic() < t1 + 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if sup_list[-1].mcu_state == WheelState.STATE_STOP_LATCHED:
                break
        assert sup_list[-1].mcu_state == WheelState.STATE_STOP_LATCHED

        clr_out = subprocess.check_output(["ros2", "run", "karv2_tools", "karv2", "clear"], env=env, text=True, timeout=10)
        assert '"accepted": true' in clr_out

        t2 = time.monotonic()
        while time.monotonic() < t2 + 3.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if sup_list[-1].mcu_state == WheelState.STATE_DISARMED:
                break
        assert sup_list[-1].mcu_state == WheelState.STATE_DISARMED

        # 3. CLI arm autonomy directly (with Nav2 idle), inject NaN Twist -> must zero, NOT clamp to +max_vel or crash
        arm_out = subprocess.check_output(
            ["ros2", "run", "karv2_tools", "karv2", "arm", "--mode", "autonomy", "--confirm"],
            env=env,
            text=True,
            timeout=10,
        )
        assert '"accepted": true' in arm_out
        t3 = time.monotonic()
        while time.monotonic() < t3 + 2.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if sup_list[-1].armed:
                break
        assert sup_list[-1].armed

        nan_tw = Twist()
        nan_tw.linear.x = float("nan")
        nan_tw.angular.z = float("nan")
        before_count = len(sup_list)
        for _ in range(6):
            cmd_pub.publish(nan_tw)
            rclpy.spin_once(node, timeout_sec=0.05)
        t4 = time.monotonic()
        while len(sup_list) < before_count + 3 and time.monotonic() < t4 + 1.5:
            rclpy.spin_once(node, timeout_sec=0.05)
        assert sup_list[-1].armed is True
        assert sup_list[-1].cmd_vx_mps == 0.0 and sup_list[-1].cmd_wz_rad_s == 0.0
        print("PASS: CLI status/start/stop/clear/arm & NaN velocity rejection verified!")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _kill_pg(proc)


def test_mission_node_tf_loss_detection_despite_recent_amcl_pose() -> None:
    """Verify mission_node does NOT trust a 15s-old /amcl_pose if map->base_footprint TF or EKF vanishes."""
    from karv2_mission.mission_node import KarV2MissionNode

    os.environ["ROS_DOMAIN_ID"] = "44"
    os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"] = "LOCALHOST"
    rclpy.init()
    mnode = KarV2MissionNode(
        parameter_overrides=[
            rclpy.parameter.Parameter("robot_profile", rclpy.Parameter.Type.STRING, str(REPO_ROOT / "config" / "robot_profile.yaml")),
            rclpy.parameter.Parameter("mission_profile", rclpy.Parameter.Type.STRING, str(REPO_ROOT / "config" / "mission_igvc_draft.yaml")),
            rclpy.parameter.Parameter("sim_mode", rclpy.Parameter.Type.BOOL, True),
            rclpy.parameter.Parameter("allow_sim_draft", rclpy.Parameter.Type.BOOL, True),
            rclpy.parameter.Parameter("require_nav_lifecycle_active", rclpy.Parameter.Type.BOOL, False),
        ]
    )
    try:
        amcl = PoseWithCovarianceStamped()
        amcl.pose.pose.position.x = 1.5
        amcl.pose.pose.position.y = 1.5
        amcl.pose.pose.orientation.w = 1.0
        amcl.pose.covariance[0] = 0.01
        amcl.pose.covariance[7] = 0.01
        amcl.pose.covariance[35] = 0.01
        mnode._on_amcl_pose(amcl)

        ekf = Odometry()
        ekf.twist.covariance[0] = 0.04
        ekf.twist.covariance[35] = 0.04
        mnode._on_ekf_odom(ekf)

        # No map->base_footprint TF exists: MUST NOT trust pose!
        obs, _ = mnode._build_observation()
        assert obs.pose_trusted is False
        print("PASS: mission_node refuses stale /amcl_pose when map->base_footprint TF is absent!")
    finally:
        mnode.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main() -> int:
    test_mission_node_tf_loss_detection_despite_recent_amcl_pose()
    test_mapping_mode_lifecycle_and_tf_and_map()
    test_cli_roundtrips_nan_rejection_and_clear_latch()
    print("ALL MAPPING & FAULT-INJECTION E2E CHECKS PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
