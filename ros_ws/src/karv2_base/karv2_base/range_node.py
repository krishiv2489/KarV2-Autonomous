"""Convert optional MCU samples into standard ROS Range messages."""
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range

from karv2_interfaces.msg import RangeSample
from .ranges import RangeClock, SENSORS


class RangeNode(Node):
    def __init__(self, **kwargs):
        super().__init__("karv2_ranges", **kwargs)
        sonar = self.declare_parameter("sonar", False).value
        tof = self.declare_parameter("tof", False).value
        self.mapper = RangeClock()
        self.outputs = {}
        for index, enabled in enumerate((sonar, sonar, tof)):
            if enabled:
                self.outputs[index] = self.create_publisher(
                    Range, "/karv2/range/" + SENSORS[index].name, qos_profile_sensor_data)
        if self.outputs:
            self.create_subscription(RangeSample, "/karv2/mcu/range", self.receive,
                                     qos_profile_sensor_data)

    def receive(self, msg):
        if msg.sensor not in self.outputs:
            return
        stamp = self.mapper.stamp(msg.boot_id, msg.sensor, msg.mcu_stamp_us,
                                  self.get_clock().now().nanoseconds)
        if stamp is None:
            return
        spec = SENSORS[msg.sensor]
        out = Range()
        out.header.stamp.sec, out.header.stamp.nanosec = divmod(stamp, 1_000_000_000)
        out.header.frame_id = spec.name + "_link"
        out.radiation_type = Range.INFRARED if msg.sensor == RangeSample.TOF else Range.ULTRASOUND
        out.field_of_view = math.radians(spec.fov_deg)
        out.min_range = spec.min_mm / 1000.0
        out.max_range = spec.max_mm / 1000.0
        out.range = spec.metres(msg.distance_mm)
        self.outputs[msg.sensor].publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = RangeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
