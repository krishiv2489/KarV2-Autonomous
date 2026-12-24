from types import SimpleNamespace as Record

import pytest

from karv2_base.evidence import expected_source, usable_scan
from karv2_base.kinematics import MonotonicMcuClock


@pytest.mark.parametrize("boot,sim", [(0x51A00001, True), (0xB5000001, True), (123, False)])
def test_wrong_source_never_establishes_readiness(boot, sim):
    assert expected_source(boot, sim)
    assert not expected_source(boot, not sim)
    assert not expected_source(0, sim)


def test_clock_rejects_reordered_packets_until_new_boot():
    clock = MonotonicMcuClock()
    first = clock.stamp_ns(1, 1000, 1_000_000)
    assert clock.stamp_ns(1, 900, 2_000_000) is None
    assert clock.stamp_ns(1, 1000, 3_000_000) is None
    assert clock.stamp_ns(1, 1100, 4_000_000) == first + 100_000
    assert clock.stamp_ns(2, 1, 5_000_000) == 5_000_000


def scan():
    return Record(header=Record(stamp=Record(sec=1, nanosec=0), frame_id="laser"),
                  ranges=[float("inf"), 1., float("nan")], range_min=.1, range_max=12.,
                  angle_min=-1., angle_max=1., angle_increment=1.)


@pytest.mark.parametrize("field,value", [
    ("ranges", []), ("ranges", [float("nan"), 0., float("inf")]),
    ("range_max", float("inf")), ("range_min", -1.), ("angle_min", float("nan")),
    ("angle_increment", 0.), ("angle_increment", -1.), ("angle_max", 25.),
])
def test_malformed_scan_cannot_refresh_gate(field, value):
    msg = scan()
    assert usable_scan(msg, 1_100_000_000, 0, .5)
    setattr(msg, field, value)
    assert not usable_scan(msg, 1_100_000_000, 0, .5)


def test_replay_and_age_limits():
    msg = scan()
    assert usable_scan(msg, 1_500_000_000, 0, .5)
    assert not usable_scan(msg, 1_500_000_001, 0, .5)
    assert not usable_scan(msg, 999_999_999, 0, .5)
    assert not usable_scan(msg, 1_200_000_000, 1_000_000_000, .5)
    msg.header.frame_id = ""
    assert not usable_scan(msg, 1_100_000_000, 0, .5)
