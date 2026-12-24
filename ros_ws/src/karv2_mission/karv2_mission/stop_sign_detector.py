"""Optional local OpenCV red-octagon STOP sign detector with temporal confirmation."""

from __future__ import annotations

from collections import deque
from typing import Sequence

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Bool

from .vision import decode_bgr, detect_red_octagon_bgr


class StopSignDetectorNode(Node):
    """Subscribes to camera image topic and publishes temporally confirmed STOP sign state."""

    def __init__(self) -> None:
        super().__init__("karv2_stop_sign_detector")
        self.declare_parameter("image_topic", "/camera/image_raw")
        self.declare_parameter("confirm_window", 5)
        self.declare_parameter("confirm_hits", 3)

        self._window = deque(maxlen=max(1, int(self.get_parameter("confirm_window").value)))
        self._hits_req = max(1, int(self.get_parameter("confirm_hits").value))
        self._pub = self.create_publisher(Bool, "/karv2/perception/stop_sign_confirmed", 10)
        topic = str(self.get_parameter("image_topic").value)
        self.create_subscription(Image, topic, self._on_image, qos_profile_sensor_data)

    def _on_image(self, msg: Image) -> None:
        arr = decode_bgr(msg.data, msg.height, msg.width, msg.step, msg.encoding)
        if arr is None:
            self._window.clear()
            self._pub.publish(Bool(data=False))
            return
        detected = detect_red_octagon_bgr(arr)
        self._window.append(1 if detected else 0)
        confirmed = sum(self._window) >= self._hits_req
        self._pub.publish(Bool(data=confirmed))


def main(args: Sequence[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StopSignDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
