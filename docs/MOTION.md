# B2 · Wheel speed limits

## What is known

[Profile revision 3](../config/robot_profile.yaml) retains the 35% electrical ceiling. The [one-second simultaneous lifted sweep](HANDOFF.md#lifted-wheel-measurements) has no 35% row. At 20%, RR had zero counts. At 30%, RR had four counts and the handoff reports 12.1 RPM. The planning cap is rounded down to 12 RPM. The 35% isolation measurements and the 100% average cannot establish a four-wheel loaded limit. Low count resolution, load, supply voltage, surface, direction and skid all matter.

The old 0.12 m/s and 0.70 rad/s combination requires 0.225 m/s at the outer wheel, about 61.4 RPM. At the provisional effective track of 0.300 m and wheel diameter of 0.070 m, 0.021 m/s and 0.14 rad/s together require 0.042 m/s, about 11.46 RPM. These are design limits. Actual ground performance is UNKNOWN.

## Command admission

For speed v and yaw rate w, the requested side speeds are v ± w × track / 2. Multiply each by 60 / (π × diameter) to get RPM. A requested zero stays stopped. Each moving wheel sets a lower and upper bound on one common multiplier. The supervisor takes the largest multiplier allowed by the body and wheel ceilings, at most one. If that multiplier violates any lower bound, the entire command becomes zero and the supervisor reports INVALID_LIMITS. Otherwise it applies the same multiplier to v and w, preserving the planned turn radius. Actual path curvature still depends on wheel tracking and slip.

The minimum magnitude is the largest of the measured minimum, 1 RPM and 60000 / (PPR × (stall timeout in ms − pulse margin in ms)). Reserve 10 ms for a control tick and round the lower bound conservatively for float32. The one-time startup allowance never makes a continuously sparse target feasible. An invalid MCU command does not refresh the lease. A rejected supervisor twist produces an explicit stationary command.

Manual steering remains open-loop duty. The mixer scales both sides together and rounds to integer duty. Duty alone cannot guarantee RPM. Finite commissioning tests retain the S1 interlocks. RPM tests require calibrated PPR on selected wheels, the reviewed duty cap and adequate pulse rate. See [S1 evidence](SAFETY.md#s1-evidence-for-decisions-24).

## Evidence required before autonomous RPM operation

The checked-in loaded field is UNKNOWN. Both the supervisor and ESP32 arm service block autonomous RPM. The synthetic 200 PPR setting belongs only to the simulation. GPIO4 feedback remains mandatory on hardware.

A future reviewed profile needs measured encoder PPR and a loaded mapping with a source, exact duty_pct, and forward and reverse records. Each record contains four min_rpm, max_rpm and breakaway_duty_pct values in FL, FR, RL, RR order. Record load, surface, supply conditions and the calibration report in the source. A lower session duty needs its own evidence. The implementation checks pure translation, pure rotation and combined maxima in both directions. Intermediate requests still need individual validation.

The loader checks structure and numeric consistency. Reviewers must verify the provenance and current operating conditions. Simulation and unit fixtures cannot establish physical calibration.

## Offline verification

From the repository root with PyYAML and pytest installed, run

```sh
python3 scripts/generate_motion_profile.py --check
PYTHONPATH=ros_ws/src/karv2_base python3 -m pytest -q ros_ws/src/karv2_base/test/test_motion_limits.py
```

After reviewing a profile change, increment its revision and regenerate the checked-in header with the same script without --check. CI compares the header to the profile. A valid legacy NVS record with a higher RPM ceiling within the old hardware bounds is narrowed in RAM. It retains its other settings and reports persisted=false. The boot path does not rewrite NVS. Invalid records still follow the existing slot selection and fallback logic. Review readback before any separately approved hardware work.

| Rule | Test |
|---|---|
| Reject unreasonable combinations, missing evidence, unsupported duty or weak wheels | test_reject_unsafe_profile |
| Unknown ground data blocks autonomy, simulation has separate limits | test_unknown_blocks_live_only, test_manual_fraction_and_session_admission, test_legacy_rpm_readback |
| Common scaling, pivot, reverse and stationary requests | test_common_scale_and_deliberate_stops |
| No clipping, speeding up or dropping one wheel | test_reject_instead_of_clipping_or_speeding_up, test_rpm_envelope |
| Sparse commands and startup bound | test_first_pulse_only |
| Legacy calibration and tighter settings survive RPM migration | test_legacy_rpm_readback |
| Rejected simulated requests, zero on infeasible twist, capped wheel targets, odometry and stop | test_sim_mcu_and_base_supervisor_end_to_end |
