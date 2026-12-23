"""Resolve arm caps before issuing a session. Zero requests the current default."""
import math


def arm_limits(duty: int, rpm: float, *, mcu_duty: int, mcu_rpm: float,
               profile_duty: int = 35, profile_rpm: float = 150.0) -> tuple[int, float] | None:
    if not 1 <= mcu_duty <= 35 or not 1 <= profile_duty <= 35:
        return None
    if not (1 <= mcu_rpm <= 150 and 1 <= profile_rpm <= 150 and math.isfinite(rpm)):
        return None
    duty_cap = min(mcu_duty, profile_duty)
    rpm_cap = min(mcu_rpm, profile_rpm)
    if not 0 <= duty <= duty_cap or (rpm != 0 and not 1 <= rpm <= rpm_cap):
        return None
    return duty or duty_cap, rpm or rpm_cap
