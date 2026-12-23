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
