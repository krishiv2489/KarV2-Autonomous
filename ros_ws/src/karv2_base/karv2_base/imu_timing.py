"""Windowed timing. Only subtract timestamps from the same clock."""
from collections import deque
from statistics import pstdev


class ImuTiming:
    def __init__(self):
        self.boot = None
        self.samples = deque(maxlen=200)
        self.rejected = 0

    def add(self, msg, received, accepted):
        if msg.boot_id != self.boot:
            self.boot = msg.boot_id
            self.samples.clear()
            self.rejected = 0
        if not accepted:
            self.rejected += 1
        self.samples.append((msg.mcu_stamp_us, msg.publish_stamp_us, received, accepted, msg.sample_seq))

    def report(self, now):
        rows = list(self.samples)
        result = {"imu_filter_rejections": self.rejected, "imu_window_samples": len(rows)}
        if not rows:
            return result
        result["imu_rx_age_ms"] = (now - rows[-1][2]) / 1000
        for idx, name in enumerate(("sample", "publish", "receive", "filtered")):
            stamps = [r[idx] for r in rows if r[idx]]
            intervals = [b - a for a, b in zip(stamps, stamps[1:])]
            if intervals and min(intervals) > 0:
                result[f"imu_{name}_hz"] = round(1e6 * len(intervals) / sum(intervals), 3)
                result[f"imu_{name}_jitter_ms"] = round(pstdev(intervals) / 1000, 3)
        first, last = rows[0], rows[-1]
        if last[0] > first[0] and last[4] > first[4]:
            result["imu_acquisition_hz"] = round(1e6 * (last[4]-first[4]) / (last[0]-first[0]), 3)
        if last[1] >= last[0] > 0:
            result["imu_sample_to_publish_ms"] = (last[1]-last[0]) / 1000
        return result
