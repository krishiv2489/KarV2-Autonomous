"""Opt-in range policy. Distances on the wire are unsigned millimetres."""
from dataclasses import dataclass
import math

from .kinematics import MonotonicMcuClock


@dataclass(frozen=True)
class Sensor:
    name: str
    min_mm: int
    max_mm: int
    fov_deg: float

    def metres(self, mm: int) -> float:
        return mm / 1000.0 if self.min_mm <= mm <= self.max_mm else math.nan


SENSORS = (Sensor("sonar_a", 20, 4000, 15.0), Sensor("sonar_b", 20, 4000, 15.0),
           Sensor("tof", 30, 2000, 25.0))


class RangeClock:
    def __init__(self):
        self.clock = MonotonicMcuClock()
        self.boot = None
        self.retired = set()
        self.last = {}

    def stamp(self, boot, sensor, us, now_ns):
        if us <= 0 or boot in self.retired or not 0 <= sensor < len(SENSORS):
            return None
        if boot != self.boot:
            if self.boot is not None:
                self.retired.add(self.boot)
            self.boot = boot
            self.last.clear()
        if us <= self.last.get(sensor, 0):
            return None
        self.last[sensor] = us
        return self.clock.stamp_ns(boot, us, now_ns, stream=SENSORS[sensor].name)
