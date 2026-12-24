"""Image decoding and sign detection without ROS runtime dependencies."""

import math


def decode_bgr(data, height, width, step, encoding):
    """Decode a ROS byte image, excluding row padding and rejecting malformed frames."""
    if (encoding not in ("rgb8", "bgr8") or height <= 0 or width <= 0
            or step < width * 3 or len(data) != height * step):
        return None
    try:
        import numpy as np
        rows = np.frombuffer(data, dtype=np.uint8).reshape(height, step)
    except (ImportError, ValueError, TypeError, BufferError):
        return None
    pixels = rows[:, :width * 3].reshape(height, width, 3)
    return pixels[:, :, ::-1] if encoding == "rgb8" else pixels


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
