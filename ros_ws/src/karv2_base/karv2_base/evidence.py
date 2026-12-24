"""Source and freshness checks shared by supervisor callbacks. No ROS dependency."""

import math

# Identifiers published by KarV2's two development adapters.
SIM_BOOT_IDS = frozenset((0x51A00001, 0xB5000001))


def expected_source(boot_id, simulated):
    return boot_id > 0 and (boot_id in SIM_BOOT_IDS) == simulated


def usable_scan(scan, now_ns, previous_ns, timeout_s):
    """Accept a new, recent scan with at least one usable return."""
    stamp = scan.header.stamp
    stamp_ns = stamp.sec * 1_000_000_000 + stamp.nanosec
    if not (stamp_ns > previous_ns and 0 <= now_ns - stamp_ns <= timeout_s * 1e9):
        return False
    if not scan.header.frame_id.strip() or len(scan.ranges) < 2:
        return False
    if not all(map(math.isfinite, (scan.range_min, scan.range_max, scan.angle_min,
                                   scan.angle_max, scan.angle_increment))):
        return False
    if not 0 <= scan.range_min < scan.range_max or scan.angle_increment == 0:
        return False
    # Some drivers describe the final beam, others the exclusive upper bound.
    span = (scan.angle_max - scan.angle_min) / scan.angle_increment
    if not len(scan.ranges) - 1.01 <= span <= len(scan.ranges) + 0.01:
        return False
    return any(scan.range_min <= distance <= scan.range_max for distance in scan.ranges)
