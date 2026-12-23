"""ROS 2 integration test verifying SimMCU + BaseSupervisor + Arm/Drive/Stop contracts."""

from __future__ import annotations

import math
import os
import signal
import subprocess
import sys
import threading
import time

import pytest
import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_srvs.srv import Trigger

from karv2_interfaces.msg import McuStatus, SupervisorStatus, WheelCommand, WheelState
from karv2_interfaces.srv import McuArm, SupervisorArm


def test_sim_mcu_and_base_supervisor_end_to_end() -> None:
    if os.environ.get("ROS_DOMAIN_ID") != "94" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        pytest.skip("Requires the isolated localhost simulation domain")
    rclpy.init()
    mcu_status: list[McuStatus] = []
    observer = Node("karv2_base_test_observer")
    imus: list[Imu] = []
    odoms: list[Odometry] = []
    joints: list[JointState] = []
    scans: list[LaserScan] = []
    sup_msgs: list[SupervisorStatus] = []
    wheel_cmds: list[WheelCommand] = []

    observer.create_subscription(McuStatus, "/karv2/mcu/status", mcu_status.append, 10)
    observer.create_subscription(Imu, "/imu/data_raw", imus.append, 10)
    observer.create_subscription(Odometry, "/wheel/odom", odoms.append, 10)
    observer.create_subscription(JointState, "/joint_states", joints.append, 10)
    observer.create_subscription(LaserScan, "/scan", scans.append, qos_profile_sensor_data)
    observer.create_subscription(SupervisorStatus, "/karv2/supervisor/status", sup_msgs.append, 10)
    observer.create_subscription(WheelCommand, "/karv2/mcu/wheel_command", wheel_cmds.append, 10)
    cmd_pub = observer.create_publisher(Twist, "/cmd_vel_safe", 10)
    sim_arm_cli = observer.create_client(McuArm, "/karv2/mcu/arm")
    arm_cli = observer.create_client(SupervisorArm, "/karv2/supervisor/arm")
    stop_cli = observer.create_client(Trigger, "/karv2/supervisor/stop")

    # Use the actual node entry points with independent executors and Python
    # interpreters. Only the observer runs in the pytest process.
    executor = SingleThreadedExecutor()
    executor.add_node(observer)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()
    children = []
    try:
        for module, params in (
            ("sim_mcu_node", []),
            ("base_supervisor_node", ["--ros-args", "-p", "sim_mode:=true",
                                      "-p", "require_tf:=false", "-p", "publish_odom_tf:=true"]),
        ):
            # Let Python service threads yield frequently on shared CI CPUs.
            # No simulated clock, ROS period or safety deadline is changed.
            script = (f"from karv2_base.{module} import main; "
                      "import sys; sys.setswitchinterval(0.0005); main()")
            children.append(subprocess.Popen([sys.executable, "-c", script, *params]))
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            assert all(child.poll() is None for child in children), "simulation process exited"
            if len(imus) >= 3 and len(odoms) >= 3 and len(joints) >= 3 and len(scans) >= 2 and len(sup_msgs) >= 2:
                if mcu_status and sup_msgs[-1].calibration_valid:
                    break
            time.sleep(0.05)

        assert len(imus) >= 3 and len(odoms) >= 3 and len(scans) >= 2
        assert mcu_status and mcu_status[-1].boot_id == 0x51A00001
        assert sup_msgs[-1].calibration_valid
        assert imus[-1].orientation_covariance[0] == -1.0
        # Must start disarmed with zero displacement
        assert sup_msgs[-1].armed is False
        assert abs(odoms[-1].pose.pose.position.x) < 1e-4

        assert arm_cli.wait_for_service(timeout_sec=2.0)
        assert sim_arm_cli.wait_for_service(timeout_sec=2.0)
        # Require separate supervisor and MCU rejection codes with no session.
        for duty, rpm in ((36, 75.0), (100, 75.0), (35, 76.0)):
            invalid = SupervisorArm.Request(
                action=SupervisorArm.Request.ACTION_ARM_BENCH_DUTY,
                owner_id=WheelCommand.OWNER_MANUAL_BENCH, max_duty_pct=duty, max_rpm=rpm)
            rejected = arm_cli.call_async(invalid)
            deadline = time.monotonic() + 2
            while not rejected.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert rejected.done() and not rejected.result().accepted
            assert rejected.result().gate_reason == SupervisorStatus.GATE_REASON_INVALID_LIMITS
            assert rejected.result().session_id == 0 and not sup_msgs[-1].armed
            direct = sim_arm_cli.call_async(McuArm.Request(
                mode=McuArm.Request.MODE_ARM_BENCH_DUTY, owner_id=WheelCommand.OWNER_MANUAL_BENCH,
                expected_config_rev=mcu_status[-1].config_rev, session_id=123,
                max_duty_pct=duty, max_rpm=rpm))
            deadline = time.monotonic() + 2
            while not direct.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert direct.done() and not direct.result().accepted
            assert direct.result().reject_reason == McuArm.Response.REJECT_INVALID_LIMITS
            assert direct.result().state == WheelState.STATE_DISARMED
            assert direct.result().active_session_id == 0
        arm_req = SupervisorArm.Request(
            action=SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM,
            owner_id=WheelCommand.OWNER_AUTONOMY,
            max_duty_pct=35,
            max_rpm=75.0,
        )
        fut = arm_cli.call_async(arm_req)
        t0 = time.monotonic()
        while not fut.done() and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        assert fut.done() and fut.result().accepted is True

        # ARM starts the MCU lease watchdog.  The supervisor must immediately
        # refresh it with a session-bearing stationary command rather than
        # relying on a later timer tick.
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline and not any(
            c.session_id > 0 and c.seq > 0 and c.mode != WheelCommand.MODE_STOP_LATCH
            for c in wheel_cmds
        ):
            time.sleep(0.02)
        assert any(
            c.session_id > 0 and c.seq > 0 and c.mode != WheelCommand.MODE_STOP_LATCH
            for c in wheel_cmds
        )

        # Non-finite NaN Twist MUST be rejected (zeroed), never turned into forward motion or crash
        nan_twist = Twist()
        nan_twist.linear.x = float("nan")
        nan_twist.angular.z = float("nan")
        for _ in range(4):
            cmd_pub.publish(nan_twist)
            time.sleep(0.05)
        assert sup_msgs[-1].armed is True
        assert math.isclose(sup_msgs[-1].cmd_vx_mps, 0.0, abs_tol=1e-6)
        assert math.isclose(sup_msgs[-1].cmd_wz_rad_s, 0.0, abs_tol=1e-6)

        # Stream forward cmd_vel_safe for 0.8s and verify forward motion
        twist = Twist()
        twist.linear.x = 0.20
        # Exclude the baseline, but retain samples taken during the drive.
        # Waiting exclusively for a callback after the stream races the executor.
        sample_index = len(odoms)
        for _ in range(16):
            cmd_pub.publish(twist)
            time.sleep(0.05)

        # Count differences can be zero on an individual short timer tick.
        # Require both thresholds on one fresh sample while the command is
        # still current. Do not send additional commands or renew the lease.
        deadline = time.monotonic() + 0.10
        while time.monotonic() < deadline:
            samples = odoms[sample_index:]
            if any(m.pose.pose.position.x > 0.05 and m.twist.twist.linear.x > 0.05 for m in samples):
                break
            time.sleep(0.005)
        else:
            raise AssertionError(
                f"No fresh forward odometry, gate={sup_msgs[-1].gate_reason}, "
                f"MCU state={mcu_status[-1].state}, last_seq={mcu_status[-1].last_cmd_seq}, "
                f"recent targets={[(c.seq, list(c.target_rpm)) for c in wheel_cmds[-5:]]}, "
                f"recent (x, vx)={[(m.pose.pose.position.x, m.twist.twist.linear.x) for m in odoms[-6:]]}"
            )
        assert sup_msgs[-1].armed

        # Stop service must disarm and latch STOP
        assert stop_cli.wait_for_service(timeout_sec=2.0)
        before_stop = len(sup_msgs)
        sfut = stop_cli.call_async(Trigger.Request())
        t0 = time.monotonic()
        while not sfut.done() and time.monotonic() - t0 < 2.0:
            time.sleep(0.02)
        assert sfut.done() and sfut.result().success is True
        # Wait for a new status carrying the STOP result, not a fixed sleep.
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            if len(sup_msgs) > before_stop:
                status = sup_msgs[-1]
                if (not status.armed and status.mcu_state == WheelState.STATE_STOP_LATCHED
                        and abs(status.actual_vx_mps) <= 0.03):
                    break
            time.sleep(0.01)
        assert len(sup_msgs) > before_stop
        assert sup_msgs[-1].armed is False
        assert sup_msgs[-1].mcu_state == WheelState.STATE_STOP_LATCHED
        assert math.isclose(sup_msgs[-1].actual_vx_mps, 0.0, abs_tol=0.03)
    finally:
        for child in reversed(children):
            child.send_signal(signal.SIGINT)
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        executor.shutdown()
        spin_thread.join(timeout=2.0)
        observer.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
