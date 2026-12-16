"""Optional local OpenCV red-octagon STOP sign detector with temporal confirmation."""

from __future__ import annotations

import math
from collections import deque
from typing import Sequence

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Bool


def detect_red_octagon_bgr(frame) -> bool:
    """Pure OpenCV geometry+color detector (no cloud/ML dependency). Returns False if cv2 unavailable."""
    try:
        import cv2  # type: ignore
        import numpy as np  # type: ignore
    except ImportError:
        return False

    if frame is None or getattr(frame, "size", 0) == 0:
        return False
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask1 = cv2.inRange(hsv, np.array([0, 90, 70]), np.array([10, 255, 255]))
    mask2 = cv2.inRange(hsv, np.array([170, 90, 70]), np.array([180, 255, 255]))
    mask = cv2.bitwise_or(mask1, mask2)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))

    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = 0.004 * float(frame.shape[0] * frame.shape[1])
    for cnt in contours:
        area = cv2.contourArea(cnt)
        if area < min_area:
            continue
        peri = cv2.arcLength(cnt, True)
        if peri <= 1e-3:
            continue
        approx = cv2.approxPolyDP(cnt, 0.03 * peri, True)
        circularity = (4.0 * math.pi * area) / (peri * peri)
        if 7 <= len(approx) <= 10 and circularity > 0.72:
            x, y, w, h = cv2.boundingRect(approx)
            aspect = float(w) / max(1.0, float(h))
            if 0.75 <= aspect <= 1.33:
                return True
    return False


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
        self.create_subscription(Image, topic, self._on_image, 5)

    def _on_image(self, msg: Image) -> None:
        try:
            import numpy as np  # type: ignore
        except ImportError:
            self._pub.publish(Bool(data=False))
            return
        if msg.encoding not in {"bgr8", "rgb8"} or msg.height == 0 or msg.width == 0:
            self._pub.publish(Bool(data=False))
            return
        arr = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        if msg.encoding == "rgb8":
            arr = arr[:, :, ::-1]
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
