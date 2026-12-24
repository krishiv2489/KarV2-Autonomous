"""ROS 2 integration test verifying SimMCU + BaseSupervisor + Arm/Drive/Stop contracts."""

from __future__ import annotations

from dataclasses import replace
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
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState, LaserScan
from std_srvs.srv import Trigger

from karv2_base.base_supervisor_node import KarV2BaseSupervisorNode
from karv2_interfaces.msg import SupervisorStatus, WheelCommand, WheelState
from karv2_interfaces.srv import McuArm, McuConfig, SupervisorArm


def test_sim_mcu_and_base_supervisor_end_to_end() -> None:
    if os.environ.get("ROS_DOMAIN_ID") != "94" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        pytest.skip("Requires the isolated localhost simulation domain")
    rclpy.init()
    base = KarV2BaseSupervisorNode(
        parameter_overrides=[
            rclpy.parameter.Parameter("sim_mode", rclpy.Parameter.Type.BOOL, True),
            rclpy.parameter.Parameter("require_tf", rclpy.Parameter.Type.BOOL, False),
            rclpy.parameter.Parameter("publish_odom_tf", rclpy.Parameter.Type.BOOL, True),
        ]
    )

    observer = Node("karv2_base_test_observer")
    imus: list[Imu] = []
    odoms: list[Odometry] = []
    joints: list[JointState] = []
    scans: list[LaserScan] = []
    sup_msgs: list[SupervisorStatus] = []
    wheel_cmds: list[WheelCommand] = []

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

    executor = MultiThreadedExecutor(num_threads=4)
    for n in (base, observer):
        executor.add_node(n)

    # A continuously ready reentrant executor can queue work faster than
    # Python worker threads run it. Yield between dispatches on CI CPUs.
    finished = threading.Event()

    def dispatch():
        while not finished.is_set():
            executor.spin_once(timeout_sec=0.02)
            finished.wait(0.001)

    spin_thread = threading.Thread(target=dispatch, daemon=True)
    # Keep the scan and encoder timers independent of supervisor service
    # callbacks. The child inherits this test's localhost-only domain.
    sim = subprocess.Popen([sys.executable, "-c", "from karv2_base.sim_mcu_node import main; main()"])
    spin_thread.start()

    try:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            assert sim.poll() is None, "SimMCU exited during discovery"
            if len(imus) >= 3 and len(odoms) >= 3 and len(joints) >= 3 and len(scans) >= 2 and len(sup_msgs) >= 2:
                if base._synced_config_rev is not None:
                    break
            time.sleep(0.05)

        assert len(imus) >= 3 and len(odoms) >= 3 and len(scans) >= 2
        assert imus[-1].orientation_covariance[0] == -1.0
        assert base._last_status is not None and base._last_status.boot_id == 0x51A00001
        assert base._synced_config_rev is not None
        # Must start disarmed with zero displacement
        assert sup_msgs[-1].armed is False
        assert abs(odoms[-1].pose.pose.position.x) < 1e-4

        assert arm_cli.wait_for_service(timeout_sec=2.0)
        assert sim_arm_cli.wait_for_service(timeout_sec=2.0)
        cfg_cli = observer.create_client(McuConfig, "/karv2/mcu/config")
        assert cfg_cli.wait_for_service(timeout_sec=2.0)
        profile = base._profile
        for op, gain in [(255, 0.35), (McuConfig.Request.OP_STAGE_RAM, 11.0)]:
            bad_cfg = cfg_cli.call_async(McuConfig.Request(
                operation=op, expected_config_rev=base._synced_config_rev,
                encoder_ppr=list(profile.encoder_ppr), motor_invert=list(profile.motor_invert),
                pid_kp=[gain] * 4, max_duty_pct=profile.max_duty_pct, max_rpm=profile.max_rpm,
                watchdog_ms=profile.watchdog_ms, reversal_deadtime_ms=profile.reversal_deadtime_ms,
                stall_timeout_ms=profile.stall_timeout_ms))
            deadline = time.monotonic() + 2
            while not bad_cfg.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert bad_cfg.done() and not bad_cfg.result().accepted
            assert bad_cfg.result().reject_reason == McuConfig.Response.REJECT_INVALID_RANGE
            assert bad_cfg.result().config_rev == base._synced_config_rev
        # Test each boundary independently on the isolated graph. A locally
        # rejected supervisor request must not consume a session identifier.
        seed = base._next_session_seed
        # Change only the supervisor's expected wiring. Do not alter MCU feedback.
        profile = base._profile
        assert base._synced_invert == profile.motor_invert
        mismatch = tuple(1 - bit for bit in profile.motor_invert)
        with base._lock:
            base._profile = replace(profile, motor_invert=mismatch)
        try:
            for action, owner in (
                (SupervisorArm.Request.ACTION_ARM_BENCH_DUTY, WheelCommand.OWNER_MANUAL_BENCH),
                (SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM, WheelCommand.OWNER_AUTONOMY),
            ):
                rejected = arm_cli.call_async(SupervisorArm.Request(action=action, owner_id=owner))
                deadline = time.monotonic() + 2
                while not rejected.done() and time.monotonic() < deadline:
                    time.sleep(0.01)
                assert rejected.done() and not rejected.result().accepted
                assert rejected.result().gate_reason == SupervisorStatus.GATE_REASON_CALIBRATION_INCOMPLETE
                assert base._next_session_seed == seed and rejected.result().session_id == 0
        finally:
            with base._lock:
                base._profile = profile
        for duty, rpm in ((36, 12.0), (100, 12.0), (35, 13.0)):
            invalid = SupervisorArm.Request(
                action=SupervisorArm.Request.ACTION_ARM_BENCH_DUTY,
                owner_id=WheelCommand.OWNER_MANUAL_BENCH, max_duty_pct=duty, max_rpm=rpm)
            rejected = arm_cli.call_async(invalid)
            deadline = time.monotonic() + 2
            while not rejected.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert rejected.done() and not rejected.result().accepted
            assert rejected.result().gate_reason == SupervisorStatus.GATE_REASON_INVALID_LIMITS
            assert rejected.result().session_id == 0 and base._next_session_seed == seed
            direct = sim_arm_cli.call_async(McuArm.Request(
                mode=McuArm.Request.MODE_ARM_BENCH_DUTY, owner_id=WheelCommand.OWNER_MANUAL_BENCH,
                expected_config_rev=base._synced_config_rev, session_id=123,
                max_duty_pct=duty, max_rpm=rpm))
            deadline = time.monotonic() + 2
            while not direct.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert direct.done() and not direct.result().accepted
            assert direct.result().reject_reason == McuArm.Response.REJECT_INVALID_LIMITS
            assert direct.result().state == WheelState.STATE_DISARMED
            assert direct.result().active_session_id == 0
        for session, owner, mode in [(0, 2, 2), (123, 0, 2), (123, 2, 99)]:
            bad = sim_arm_cli.call_async(McuArm.Request(
                mode=mode, owner_id=owner, expected_config_rev=base._synced_config_rev, session_id=session))
            deadline = time.monotonic() + 2
            while not bad.done() and time.monotonic() < deadline:
                time.sleep(0.01)
            assert bad.done() and not bad.result().accepted
            assert bad.result().reject_reason == McuArm.Response.REJECT_INVALID_LIMITS
        arm_req = SupervisorArm.Request(
            action=SupervisorArm.Request.ACTION_ARM_AUTONOMY_RPM,
            owner_id=WheelCommand.OWNER_AUTONOMY,
            max_duty_pct=35,
            max_rpm=12.0,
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

        # A moving wheel below the pulse floor rejects the whole twist.
        tiny = Twist()
        tiny.linear.x = 0.001
        start = len(sup_msgs)
        for _ in range(6):
            cmd_pub.publish(tiny)
            time.sleep(0.05)
        assert any(s.gate_reason == SupervisorStatus.GATE_REASON_INVALID_LIMITS
                   and s.cmd_vx_mps == 0.0 for s in sup_msgs[start:])
        assert all(not any(cmd.target_rpm) for cmd in wheel_cmds)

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
            if any(m.pose.pose.position.x > 0.006 and m.twist.twist.linear.x > 0.005 for m in samples):
                break
            time.sleep(0.005)
        else:
            raise AssertionError(
                f"No fresh forward odometry, gate={sup_msgs[-1].gate_reason}, "
                f"MCU state={base._last_status.state}, last_seq={base._last_status.last_cmd_seq}, "
                f"recent targets={[(c.seq, list(c.target_rpm)) for c in wheel_cmds[-5:]]}, "
                f"recent (x, vx)={[(m.pose.pose.position.x, m.twist.twist.linear.x) for m in odoms[-6:]]}"
            )
        assert sup_msgs[-1].armed
        expected = 0.021 * 60 / (math.pi * 0.070)
        assert any(list(cmd.target_rpm) == pytest.approx([expected] * 4) for cmd in wheel_cmds)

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
        disarm = arm_cli.call_async(SupervisorArm.Request(action=SupervisorArm.Request.ACTION_DISARM))
        deadline = time.monotonic() + 2
        while not disarm.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        assert disarm.done() and disarm.result().mcu_state == WheelState.STATE_STOP_LATCHED
        from karv2_base.base_supervisor_node import arm_rejection_gate
        assert arm_rejection_gate(McuArm.Response.REJECT_STOP_LATCHED) == SupervisorStatus.GATE_REASON_STOP_LATCHED
        assert arm_rejection_gate(McuArm.Response.REJECT_INVALID_LIMITS) == SupervisorStatus.GATE_REASON_INVALID_LIMITS
    finally:
        finished.set()
        spin_thread.join(timeout=2.0)
        sim.send_signal(signal.SIGINT)
        try:
            sim.wait(timeout=3)
        except subprocess.TimeoutExpired:
            sim.kill()
            sim.wait()
        executor.shutdown()
        for n in (observer, base):
            n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def test_isolated_optional_range_topics():
    if os.environ.get("ROS_DOMAIN_ID") != "94" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        pytest.skip("Requires the isolated localhost simulation domain")
    from karv2_base.range_node import RangeNode
    from karv2_interfaces.msg import RangeSample
    from sensor_msgs.msg import Range

    rclpy.init()
    node = RangeNode()
    try:
        assert not node.outputs
        node.destroy_node()
        node = RangeNode(parameter_overrides=[
            rclpy.parameter.Parameter(name, value=True) for name in ("sonar", "tof")])
        raw = node.create_publisher(RangeSample, "/karv2/mcu/range", qos_profile_sensor_data)
        names = ("sonar_a", "sonar_b", "tof")
        received = [[], [], []]
        for name, data in zip(names, received):
            node.create_subscription(Range, "/karv2/range/" + name, data.append,
                                     qos_profile_sensor_data)
        deadline = time.monotonic() + 8
        for mm in (450, 0):
            for data in received:
                data.clear()
            while not all(received) and time.monotonic() < deadline:
                for sensor in range(3):
                    raw.publish(RangeSample(boot_id=1, mcu_stamp_us=time.monotonic_ns() // 1000,
                                            sensor=sensor, distance_mm=mm))
                end = time.monotonic() + 0.1
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.01)
            assert all(received)
            for index, data in enumerate(received):
                sample = data[-1]
                assert sample.header.frame_id == names[index] + "_link"
                assert sample.header.stamp.sec > 0
                assert sample.radiation_type == (Range.INFRARED if index == 2 else Range.ULTRASOUND)
                assert sample.field_of_view == pytest.approx(math.radians(25 if index == 2 else 15))
                if mm:
                    assert sample.range == pytest.approx(0.45)
                else:
                    assert math.isnan(sample.range)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def test_reboot_and_delayed_packets_do_not_restore_freshness():
    if os.environ.get("ROS_DOMAIN_ID") != "94" or os.environ.get("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST":
        pytest.skip("Requires the isolated localhost simulation domain")
    from karv2_interfaces.msg import McuStatus, ImuRaw

    rclpy.init()
    base = KarV2BaseSupervisorNode(parameter_overrides=[
        rclpy.parameter.Parameter("sim_mode", rclpy.Parameter.Type.BOOL, True)])
    try:
        boot = 0x51A00001
        base._on_mcu_status(McuStatus(boot_id=boot, mcu_stamp_us=1000, config_rev=1))
        receipt = base._last_status_mono
        base._on_mcu_status(McuStatus(boot_id=boot, mcu_stamp_us=900, config_rev=2))
        assert base._last_status.config_rev == 1 and base._last_status_mono == receipt
        base._on_wheel_state(WheelState(boot_id=boot, mcu_stamp_us=1100, config_rev=1))
        assert base._last_wheel_mono is not None
        epoch = base._stop_epoch
        base._on_mcu_status(McuStatus(boot_id=0xB5000001, mcu_stamp_us=1, config_rev=1))
        assert base._stop_epoch > epoch and base._last_wheel_mono is None
        base._on_mcu_status(McuStatus(boot_id=boot, mcu_stamp_us=1300, config_rev=1))
        assert base._last_status.boot_id == 0xB5000001
        base._on_wheel_state(WheelState(boot_id=boot, mcu_stamp_us=1200, config_rev=1))
        base._on_imu_raw(ImuRaw(boot_id=boot, mcu_stamp_us=1200, valid=True))
        assert base._last_wheel_mono is None and base._last_imu_mono is None
        assert not base._armed_by_supervisor
        base._on_scan(LaserScan())
        assert base._last_scan_mono is None
    finally:
        base.destroy_node()
        rclpy.shutdown()
