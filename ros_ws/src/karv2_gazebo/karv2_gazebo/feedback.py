"""Pure simulation helpers. Positions are continuous radians, counts are unsigned."""
import math

from karv2_base.wheels import WHEEL_JOINT_NAMES


class Encoders:
    def __init__(self):
        self.previous = None
        self.stamp = -1
        self.total = [0.0] * 4

    def sample(self, names, positions, stamp, ppr):
        if stamp <= self.stamp or len(names) != len(set(names)) or len(names) != len(positions):
            return None
        values = dict(zip(names, positions))
        angles = [values.get(name, math.nan) for name in WHEEL_JOINT_NAMES]
        if not all(map(math.isfinite, angles)):
            return None
        delta = [x - y for x, y in zip(angles, self.previous or angles)]
        dt = (stamp - self.stamp) / 1e9
        self.previous, self.stamp = angles, stamp
        rpm = [d / math.tau * 60 / dt for d in delta]
        for i, d in enumerate(delta):
            self.total[i] += abs(d) / math.tau * ppr[i]
        return [int(c) for c in self.total], rpm


def expired(now_ms, last_cmd, watchdog, inputs):
    return now_ms - last_cmd >= watchdog or any(
        t is None or now_ms - t >= limit for t, limit in inputs
    )


class Drive:
    def __init__(self):
        self.last_nonzero = [0.0] * 4
        self.zero_since = [None] * 4
        self.progress = [None] * 4
        self.counts = [0] * 4

    def step(self, now, targets, counts, deadtime, stall):
        output = []
        for i, target in enumerate(targets):
            if target * self.last_nonzero[i] < 0:
                start = self.zero_since[i]
                if start is None or now - start < deadtime:
                    target = 0.0
            if target:
                self.last_nonzero[i] = target
                self.zero_since[i] = None
                since = self.progress[i]
                if since is not None and (now - since > stall or
                                          (now - since == stall and counts[i] == self.counts[i])):
                    return None
                if since is None or counts[i] > self.counts[i]:
                    self.progress[i] = now
            else:
                if self.zero_since[i] is None:
                    self.zero_since[i] = now
                self.progress[i] = None
            self.counts[i] = counts[i]
            output.append(target)
        return output
