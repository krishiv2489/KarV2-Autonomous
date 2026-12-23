"""Wheel feasibility in FL/FR/RL/RR order. No ROS or device dependency."""
from dataclasses import dataclass
import math
import struct

from .wheels import by_side


@dataclass(frozen=True)
class Band:
    low: float
    high: float


@dataclass(frozen=True)
class Envelope:
    forward: tuple[Band, ...]
    reverse: tuple[Band, ...]
    duty: int
    max_rpm: float
    max_v: float
    max_w: float
    diameter: float
    track: float


@dataclass(frozen=True)
class Command:
    v: float
    w: float
    rpm: tuple[float, ...]
    scale: float


def float32_ceiling(value):
    """Smallest float32 at least as large as the positive, bounded input."""
    packed = struct.pack(">f", value)
    rounded = struct.unpack(">f", packed)[0]
    if rounded >= value:
        return rounded
    bits = struct.unpack(">I", packed)[0]
    return struct.unpack(">f", struct.pack(">I", bits + 1))[0]


def positive(value):
    if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
        raise ValueError("expected a finite positive measurement")
    return value


def vector(values):
    if not isinstance(values, list) or len(values) != 4:
        raise ValueError("expected four wheel values")
    return tuple(positive(v) for v in values)


def provenance(data):
    source = data.get("source")
    if not isinstance(source, str) or source.strip().upper() in ("", "UNKNOWN"):
        raise ValueError("missing measurement source")


def envelope(profile, motion, *, simulated=False):
    """Return None for uncommissioned ground motion. Validate planning caps even then."""
    if not isinstance(motion, dict):
        raise ValueError("missing motion evidence")
    provenance(motion)
    table = motion.get("lifted_rpm_by_duty_pct")
    if not isinstance(table, dict) or not table:
        raise ValueError("missing simultaneous sweep")
    for duty, row in table.items():
        if type(duty) is not int or not 1 <= duty <= 35 or not isinstance(row, list) or len(row) != 4:
            raise ValueError("invalid sweep row")
        if any(type(v) not in (int, float) or not math.isfinite(v) or v < 0 for v in row):
            raise ValueError("invalid sweep RPM")
    duty = profile.max_duty_pct
    eligible = [x for x in table if x <= duty]
    floors = vector(motion.get("startup_duty_pct"))
    if any(type(x) is not int for x in floors) or not eligible or max(floors) > max(eligible):
        raise ValueError("no supported simultaneous breakaway row")
    rpm = positive(profile.max_rpm)
    if rpm > min(table[max(eligible)]):
        raise ValueError("RPM exceeds weakest measured wheel at supported duty")
    diameter = positive(profile.wheel_diameter_m)
    track = positive(profile.effective_track_width_m)
    v, w = positive(profile.max_linear_vel_mps), positive(profile.max_angular_vel_rad_s)
    if (v + w * track / 2) * 60 / (math.pi * diameter) > rpm:
        raise ValueError("combined linear and angular maxima exceed wheel RPM")
    margin = motion.get("pulse_margin_ms")
    if type(margin) is not int or not 10 <= margin < profile.stall_timeout_ms:
        raise ValueError("invalid pulse timing margin")
    loaded = motion.get("loaded")
    if not simulated and loaded == "UNKNOWN":
        return None
    if not simulated:
        if not isinstance(loaded, dict) or type(loaded.get("duty_pct")) is not int or loaded["duty_pct"] != duty:
            raise ValueError("no loaded measurements at this exact duty")
        provenance(loaded)
        if not profile.ppr_calibrated:
            raise ValueError("loaded motion needs calibrated PPR")
    ppr = profile.encoder_ppr

    def bands(direction):
        if simulated:
            lows, highs = (1.0,) * 4, (rpm,) * 4
        else:
            data = loaded.get(direction)
            if not isinstance(data, dict):
                raise ValueError(f"missing {direction} measurements")
            lows, highs = vector(data.get("min_rpm")), vector(data.get("max_rpm"))
            if max(vector(data.get("breakaway_duty_pct"))) > duty:
                raise ValueError("breakaway exceeds duty")
        result = []
        for i in range(4):
            pulse_min = 60000 / (positive(ppr[i]) * (profile.stall_timeout_ms - margin))
            # Allow for float32 rounding of target, PPR and products on the MCU.
            low = max(lows[i], pulse_min * (1 + 1e-6), 1.0)
            if low <= rpm:
                low = float32_ceiling(low)
            if highs[i] < rpm or low > rpm:
                raise ValueError(f"{direction} wheel {i} cannot sustain configured RPM range")
            result.append(Band(low, rpm))
        return tuple(result)

    limits = Envelope(bands("forward"), bands("reverse"), duty, rpm, v, w, diameter, track)
    for linear, angular in ((v, 0), (0, w), (v, w), (v, -w)):
        for sign in (-1, 1):
            resolve(limits, sign * linear, sign * angular, duty, rpm)
    return limits


def resolve(limits, v, w, duty, rpm):
    """Find the largest common scale in (0,1]. Never increase a request."""
    if not limits or duty != limits.duty or not 0 < rpm <= limits.max_rpm:
        raise ValueError("unsupported session")
    if not math.isfinite(v) or not math.isfinite(w):
        raise ValueError("nonfinite twist")
    half = w * (limits.track / 2)
    pair = (v - half, v + half)
    scale = min(1.0, limits.max_v / abs(v) if v else 1.0,
                limits.max_w / abs(w) if w else 1.0)
    required = 0.0
    targets = []
    for i, speed in enumerate(by_side(*pair)):
        target = speed * 60 / (math.pi * limits.diameter)
        if not math.isfinite(target) or (speed and not target):
            raise ValueError("invalid wheel speed")
        if target:
            band = (limits.forward if target > 0 else limits.reverse)[i]
            required = max(required, band.low / abs(target))
            scale = min(scale, min(rpm, band.high) / abs(target))
        targets.append(target)
    if not scale or required > scale:
        raise ValueError("no common scale meets all moving wheel minima")
    return Command(v * scale, w * scale, tuple(t * scale for t in targets), scale)


def supports_session(limits, duty, rpm):
    return bool(limits and duty == limits.duty and
                all(b.low <= rpm <= b.high for b in limits.forward + limits.reverse))


def duty_pair(v, w, profile, cap):
    """Map manual input fractions to open-loop duty. No RPM guarantee."""
    half = w * (profile.effective_track_width_m / 2)
    peak = max(profile.max_linear_vel_mps, abs(v - half), abs(v + half),
               abs(w) / profile.max_angular_vel_rad_s * profile.max_linear_vel_mps)
    if not math.isfinite(peak):
        return 0, 0
    return round((v - half) / peak * cap), round((v + half) / peak * cap)
