"""Acceptance check for the dedicated device-free B5 container only."""
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan, JointState
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener

from karv2_gazebo.isolation import check_isolation
from karv2_base.wheels import WHEEL_JOINT_NAMES
from karv2_interfaces.msg import ImuRaw, McuStatus, SupervisorStatus, WheelCommand, WheelState
from karv2_interfaces.srv import SupervisorArm


def main():
    check_isolation()
    rclpy.init()
    node = rclpy.create_node("karv2_harmonic_probe")
    tf = Buffer()
    _listener = TransformListener(tf, node)
    seen = {}
    topics = {
        "/scan": LaserScan, "/imu/data_raw": Imu, "/wheel/odom": Odometry, "/joint_states": JointState,
        "/karv2/mcu/status": McuStatus, "/karv2/mcu/wheel_state": WheelState,
        "/karv2/mcu/imu": ImuRaw, "/karv2/supervisor/status": SupervisorStatus,
    }
    for topic, typ in topics.items():
        node.create_subscription(typ, topic, lambda m, t=topic: seen.update({t: m}), qos_profile_sensor_data)
    arm = node.create_client(SupervisorArm, "/karv2/supervisor/arm")
    stop = node.create_client(Trigger, "/karv2/supervisor/stop")
    pub = node.create_publisher(Twist, "/karv2/cmd_vel_manual", 1)

    def wait(check, timeout, label, stream=None):
        end = time.monotonic() + timeout
        next_send = 0
        while time.monotonic() < end:
            if stream and time.monotonic() >= next_send:
                pub.publish(stream)
                next_send = time.monotonic() + .04
            rclpy.spin_once(node, timeout_sec=.01)
            if check():
                print("PASS", label)
                return
        print(node.get_topic_names_and_types(), sorted(seen), seen.get("/karv2/supervisor/status"))
        raise RuntimeError(label)

    def status():
        return seen["/karv2/supervisor/status"]

    def wheels():
        return seen["/karv2/mcu/wheel_state"]

    wait(lambda: topics.keys() <= seen.keys() and status().mcu_ready and status().tf_ready
         and status().imu_fresh and status().scan_fresh and status().odom_fresh
         and arm.service_is_ready() and stop.service_is_ready(), 90, "sensor and service discovery")
    for name in (*topics, "/karv2/mcu/wheel_command"):
        assert node.count_publishers(name) == 1, name
    assert not status().armed and wheels().physical_inhibit == WheelState.INHIBIT_UNKNOWN
    assert not seen["/karv2/mcu/status"].config_persisted
    assert seen["/karv2/mcu/status"].imu_identity == 0
    assert seen["/karv2/mcu/status"].boot_id == wheels().boot_id == 0xB5000001
    assert tuple(seen["/joint_states"].name) == WHEEL_JOINT_NAMES
    assert seen["/imu/data_raw"].header.frame_id == "imu_link"
    assert 8 < seen["/imu/data_raw"].linear_acceleration.z < 12
    scan = seen["/scan"]
    assert scan.header.frame_id == "laser" and len(scan.ranges) == 360
    assert math.isclose(scan.ranges[180], 2.0, abs_tol=.08), scan.ranges[180]
    wait(lambda: all(tf.can_transform("odom", frame, rclpy.time.Time())
                     for frame in ("base_footprint", "imu_link", "laser")), 5, "TF tree")
    request = SupervisorArm.Request(action=SupervisorArm.Request.ACTION_ARM_BENCH_DUTY,
                                    owner_id=WheelCommand.OWNER_MANUAL_BENCH)
    future = arm.call_async(request)
    wait(future.done, 4, "simulated supervisor response")
    assert future.result().accepted, future.result()
    forward = Twist()
    forward.linear.x = .021
    initial = list(wheels().encoder_count)
    start = seen["/wheel/odom"].pose.pose.position.x
    wait(lambda: all(x > y for x, y in zip(wheels().encoder_count, initial))
         and seen["/wheel/odom"].pose.pose.position.x > start + .002, 5, "four encoder deltas and forward odometry", forward)
    wait(lambda: seen["/scan"].ranges[180] < scan.ranges[180] - .003
         and math.isfinite(seen["/scan"].ranges[180]), 5, "wall distance decreases with chassis motion", forward)
    wait(lambda: not any(wheels().target_rpm) and not any(wheels().applied_duty_pct),
         2, "velocity stream dropout")
    future = stop.call_async(Trigger.Request())
    wait(lambda: future.done() and not status().armed and wheels().state == WheelState.STATE_STOP_LATCHED,
         4, "explicit simulated STOP")
    assert future.result().success
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
