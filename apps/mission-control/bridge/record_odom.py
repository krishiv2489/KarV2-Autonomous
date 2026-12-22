"""Capture planar wheel odometry for Mission Control without motor commands."""
import argparse
import json
import math
import time


class Capture:
    def __init__(self, topic):
        self.data = dict(schema='karv2.odom.v1', topic=topic, rows=[])
        self.start = None

    def append(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
        if not math.isclose(math.hypot(q.x, q.y, q.z, q.w), 1, abs_tol=.01):
            raise ValueError("Invalid rotation")
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        frame = msg.header.frame_id
        if not frame or self.data.setdefault('frame', frame) != frame:
            raise ValueError("Missing or changing odometry frame")
        if self.start is None:
            self.start = ns
        row = [(ns-self.start)/1e9, p.x, p.y, yaw, v.linear.x, v.angular.z]
        rows = self.data['rows']
        if not all(map(math.isfinite, row)) or (rows and row[0] <= rows[-1][0]):
            raise ValueError("Non-finite sample or non-increasing ROS timestamp")
        rows.append(row)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output')
    parser.add_argument('--topic', default='/wheel/odom')
    parser.add_argument('--seconds', type=int, choices=range(1, 601), metavar='1..600', default=30)
    args = parser.parse_args()
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    capture = Capture(args.topic)
    rclpy.init(args=[])
    node = rclpy.create_node('karv2_odom_recorder')
    try:
        node.create_subscription(Odometry, args.topic, capture.append, qos_profile_sensor_data)
        end = time.monotonic() + args.seconds
        while rclpy.ok() and time.monotonic() < end and len(capture.data['rows']) < 30000:
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if len(capture.data['rows']) < 2:
        raise SystemExit("Insufficient samples. Check topic, ROS domain and publisher.")
    with open(args.output, 'x', encoding='utf8') as f:
        json.dump(capture.data, f, allow_nan=False)
    print(len(capture.data['rows']), 'samples saved')


if __name__ == '__main__':
    main()
