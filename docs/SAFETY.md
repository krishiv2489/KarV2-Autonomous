# KarV2 Safety Design & Interlocks

## 1. Hardware Safety Boundaries

- **Physical Motor-Power Cutoff Mandatory**: Software STOP (`McuStop`, `SupervisorArm`, `collision_monitor`, or `karv2 stop`) is **NOT** a safety-rated E-stop. Before any powered wheel test (Gate G3) or ground operation (Gates G5–G8), verify a real physical motor-power disconnect/switch + downstream pulldown.
- **No automatic restart**. All paths require independent configured GPIO4 feedback at RELEASED_RUN. GPIO23 output and operator acknowledgement cannot prove release. UNKNOWN, missing or asserted feedback blocks a start and faults active authority. Restoring release cannot clear the fault or resume motion. Default firmware intentionally reports UNKNOWN. Hardware verification is outstanding.

## 2. Firmware Hard Invariants (`firmware/core/include/karv2/hw_pins.h`)

- **Safe Boot**: `kv2_motor_hw_safe_boot()` runs as the very first call in `app_main()`, setting `GPIO23` and all 8 PWM pins output LOW.
- **Mutual Exclusion on H-Bridge**: For every wheel, `RPWM` and `LPWM` are never active simultaneously. `GPIO23` enable is lowered for zero output or a direct polarity change.
- **Reversal Deadtime**: Hard minimum `>= 80 ms` (`KV2_HARD_MIN_REVERSAL_MS`) at zero duty before energizing the opposite bridge polarity.
- **Command Watchdog**: Hard maximum `<= 300 ms` (`KV2_HARD_MAX_WATCHDOG_MS`, default `300 ms`). Stale, replayed (`seq <= last_seq`), wrong-session, wrong-owner, non-finite, or out-of-range commands are rejected; lease expiry immediately zeroes motors and latches `KV2_FAULT_WATCHDOG`.
- **Duty**. KV2_HARD_MAX_DUTY_PCT is 35% in either direction. Lower configuration and session limits apply. All modes use the same slew and deadtime. A [finite test](INTERFACES.md#finite-test-protocol) needs its own live lease even if the requested duration is longer.
- **No pulses**. Start monitoring each wheel at the first nonzero applied duty, including direct PWM below breakaway. In RPM mode freeze the initial budget at the lesser of 5000 ms and the greater of the configured timeout and ceil(60000 / (absolute RPM × PPR) + 100 + 50) ms. With no RPM target there is no estimated pulse interval, so direct duty uses the configured timeout from the start.
- **Tracking**. The first positive count ends startup. Each further positive count refreshes only the sustained timeout (at most 600 ms). A pulse on the boundary counts. A later one cannot rescue an expired window. Missing progress latches the wheel stall fault and zeros all outputs. Invalid encoder input, missing or future acquisition times, samples as old as the configured watchdog, or decreasing counts under drive latch an encoder hardware fault requiring reboot. A genuine zero output ends the interval. Control ticks sample these conditions, so physical response time remains UNKNOWN.
- **Agent Loss Protection**: On micro-ROS Agent disconnect (`rmw_uros_ping_agent` failure or repeated publish errors), MCU immediately drops active authority and transitions to `STOP_LATCHED`.

## 3. Host Supervisor & Nav2 Chain (`karv2_base` + `karv2_bringup`)

- **Explicit Arming**: Bringup (`--mode bench|mapping|localize|mission|sim`) always starts **DISARMED**.
- **Independent inhibit gate**: Live autonomy cannot arm or publish motion when MCU `physical_inhibit` is `UNKNOWN` or `ASSERTED_STOP`; only explicit `RELEASED_RUN` feedback passes this gate. The GPIO23 enable command is not used as a substitute for physical cutoff proof.
- **Single Velocity Chain**: `/cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel_safe -> karv2_base_node`.
- **Continuous Readiness Gate**: `karv2_base_node` immediately revokes motion if MCU goes offline, faulted, stop-latched, PPR uncalibrated, LiDAR scan stale (`> 0.50 s`), TF unavailable, tilt exceeds limits (`18 deg` roll / `20 deg` pitch), or sustained wheel disagreement/slip occurs.
- **Terminal Disconnect Rule**: Manual bench / calibration sessions (`karv2 motor-test`, `karv2 tui`) cancel and release-to-neutral on `SIGINT`, `SIGTERM`, `SIGHUP`, or unmount. Intentionally started autonomous missions (`karv2 mission start`) run onboard without requiring an active laptop/SSH session.

## S1 evidence for decisions 2–4

The firmware model uses synthetic sensor samples. The isolated graph uses SimMCU. Neither measures GPIO4 voltage, physical cutoff, timing on the ESP32 or wheel motion.

| Rule | Regression test and observable result |
|---|---|
| 35% ceiling in both directions, including finite tests | `test_finite_boundaries` accepts ±35 and rejects ±36. `test_motion_bounds` rejects requests through ±100 with a lower 25% cap. |
| Runtime changes can only tighten the hard bounds | `test_motion_bounds` rejects 36%, 301 ms watchdog, 79 ms reversal and 601 ms stall. `test_editable_metadata_cannot_relax_motion_limits` widens YAML metadata and verifies the host still rejects all four. |
| No silent arm fallback | `test_arm_limits_do_not_fall_back_on_invalid_input` checks MCU rejection. `test_arm_limits_use_stricter_profile_or_readback` covers tighter caps. `test_sim_mcu_and_base_supervisor_end_to_end` requires separate rejection at both ROS services before the valid simulated drive. |
| Released independent inhibit, no automatic restart | `test_all_output_paths` covers unconfigured, UNKNOWN and asserted inputs. `test_closed_loop_pid_and_stall_and_inhibit` checks release cannot restart. `test_bench_rejects_missing_or_asserted_feedback` and `test_unknown_gpio4_feedback_blocks_manual_arm_without_touching_ros_arm` cover HTTP admission. |
| 300 ms maximum lease, including finite tests | `test_lease_expiry_in_every_motion_mode` requires output at 299 ms and a watchdog fault with zero output at 300 ms, even with a 5000 ms requested drive lease. `test_motion_bounds` checks wrong-session, repeated and expired renewals with a 200 ms watchdog. |
| Renewal ownership and finite duration | `test_wheel_test_renewal_is_bounded_and_owner_specific` and `test_bench_duty_respects_lower_cap_and_only_owner_renews` check client separation. `test_finite_boundaries` covers agent loss and late renewal. |
| Zero before reversal | `test_arm_watchdog_reversal_and_stop` checks zero at 79 ms and opposite polarity at 80 ms. |
| Missing pulses stop every mode | `test_all_output_paths` checks manual-style duty, RPM and both finite modes. `test_noncounting_encoder_in_manual_and_finite_duty` freezes each wheel in turn with the other three counting, with and without an initial pulse. Both duty paths fault at 600 ms despite valid keepalives. |
| Invalid feedback never resets or renews monitoring | `test_all_output_paths` requires an encoder fault on invalid input. `test_finite_boundaries` covers stale and missing samples. |
| One-time first-pulse budget | `test_first_pulse_only` checks extended RPM acquisition, the 5 s cap and a return to 600 ms after one pulse. `test_noncounting_encoder_in_manual_and_finite_duty` checks the configured timeout from first nonzero duty when RPM is unknown. |
| Retired two-count setting | `test_motion_bounds` reads a CRC-valid v1 blob with the old field populated, then verifies it writes back as zero. `test_first_pulse_only` checks one pulse ends acquisition. |
| Manual remains duty controlled | `test_manual_drive_uses_supervisor_session_and_zeros_on_release` checks the manual owner, duty arm action and release. The native manual regression checks ACTIVE_DUTY. |

## Future manual RPM control (proposal only)

Keep browser ownership, hold-to-run, release, STOP and the dedicated manual input. Add a distinct manual RPM arm action and retain the manual owner. Require validated PPR and loaded forward and reverse speed ranges for each wheel. Convert the requested twist to wheel RPM, applying one common scale to preserve curvature. Reject the whole command if a moving wheel cannot meet its minimum. Use the MCU wheel controllers with the same interlocks. Show requested and measured RPM, saturation and fault reasons. Never fall back automatically to duty. Verify the new path in simulation and require separate hardware approval before commissioning.
