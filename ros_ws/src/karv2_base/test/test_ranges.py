import math
import pytest

from karv2_base.ranges import RangeClock, SENSORS


@pytest.mark.parametrize("sensor", SENSORS)
def test_range_limits_and_invalid(sensor):
    assert sensor.metres(sensor.min_mm) == sensor.min_mm / 1000
    assert sensor.metres(sensor.max_mm) == sensor.max_mm / 1000
    for value in (0, sensor.min_mm - 1, sensor.max_mm + 1):
        assert math.isnan(sensor.metres(value))


def test_range_clock_rejects_stale_and_retired_boot():
    c = RangeClock()
    assert c.stamp(1, 0, 0, 100) is None
    assert c.stamp(1, 3, 1, 100) is None
    assert c.stamp(1, 0, 42, 100) == 100
    assert c.stamp(1, 1, 42, 100) == 100
    assert c.stamp(1, 0, 42, 200) is None
    assert c.stamp(1, 0, 41, 200) is None
    assert c.stamp(1, 0, 43, 200) == 1100
    assert c.stamp(2, 0, 1, 300) > 1100
    assert c.stamp(1, 0, 44, 400) is None
