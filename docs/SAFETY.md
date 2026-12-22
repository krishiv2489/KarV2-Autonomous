# KarV2 Safety Design & Interlocks

## 1. Hardware Safety Boundaries

- **Physical Motor-Power Cutoff Mandatory**: Software STOP (`McuStop`, `SupervisorArm`, `collision_monitor`, or `karv2 stop`) is **NOT** a safety-rated E-stop. Before any powered wheel test (Gate G3) or ground operation (Gates G5–G8), verify a real physical motor-power disconnect/switch + downstream pulldown.
- **No-Restart Interlock**: Opening and reclosing a hardware inhibit switch in the `GPIO23` enable bus must NEVER cause automatic motion restart. Configured feedback latches `KV2_STATE_FAULT` (`KV2_FAULT_INHIBIT_TRIP`) for asserted, unknown, or invalid feedback; normal manual/autonomous authority also fails closed on `UNKNOWN`. The explicitly supervised finite wheel-test service may proceed with `UNKNOWN` only while GPIO4 feedback is deliberately unconfigured; this does not verify or report physical inhibit release and never replaces the independent physical motor-power cutoff. Any actual configured inhibit trip zeroes outputs and revokes the session. Releasing the switch does not clear that latch. On watchdog, agent disconnect, or reset, firmware reverts to `DISARMED` / `STOP_LATCHED` requiring explicit operator clear and re-arm.

## 2. Firmware Hard Invariants (`firmware/core/include/karv2/hw_pins.h`)

- **Safe Boot**: `kv2_motor_hw_safe_boot()` runs as the very first call in `app_main()`, setting `GPIO23` and all 8 PWM pins output LOW.
- **Mutual Exclusion on H-Bridge**: For every wheel, `RPWM` and `LPWM` are never active simultaneously. `GPIO23` enable is lowered before updating LEDC duty registers.
- **Reversal Deadtime**: Hard minimum `>= 80 ms` (`KV2_HARD_MIN_REVERSAL_MS`) at zero duty before energizing the opposite bridge polarity.
- **Command Watchdog**: Hard maximum `<= 350 ms` (`KV2_HARD_MAX_WATCHDOG_MS`, default `300 ms`). Stale, replayed (`seq <= last_seq`), wrong-session, wrong-owner, non-finite, or out-of-range commands are rejected; lease expiry immediately zeroes motors and latches `KV2_FAULT_WATCHDOG`.
- **Stall / No-Pulse Protection**: Closed-loop RPM drive starts the no-pulse clock at each wheel's measured breakaway floor (22% FL/FR/RL, 27% RR; never above the active duty cap). The configured `stall_timeout_ms` (`600 ms` default) remains the normal rule; at sparse low RPM the firmware extends only that wheel's bounded observation window to cover the configured pulse count at the requested RPM plus a 100 ms startup/phase margin, capped at 5 s. A wheel with no qualifying encoder progress still latches `KV2_FAULT_STALL_xx`, zeroes all wheels, and refuses automatic retries.
- **Agent Loss Protection**: On micro-ROS Agent disconnect (`rmw_uros_ping_agent` failure or repeated publish errors), MCU immediately drops active authority and transitions to `STOP_LATCHED`.

## 3. Host Supervisor & Nav2 Chain (`karv2_base` + `karv2_bringup`)

- **Explicit Arming**: Bringup (`--mode bench|mapping|localize|mission|sim`) always starts **DISARMED**.
- **Independent inhibit gate**: Live autonomy cannot arm or publish motion when MCU `physical_inhibit` is `UNKNOWN` or `ASSERTED_STOP`; only explicit `RELEASED_RUN` feedback passes this gate. The GPIO23 enable command is not used as a substitute for physical cutoff proof.
- **Single Velocity Chain**: `/cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel_safe -> karv2_base_node`.
- **Continuous Readiness Gate**: `karv2_base_node` immediately revokes motion if MCU goes offline, faulted, stop-latched, PPR uncalibrated, LiDAR scan stale (`> 0.50 s`), TF unavailable, tilt exceeds limits (`18 deg` roll / `20 deg` pitch), or sustained wheel disagreement/slip occurs.
- **Terminal Disconnect Rule**: Manual bench / calibration sessions (`karv2 motor-test`, `karv2 tui`) cancel and release-to-neutral on `SIGINT`, `SIGTERM`, `SIGHUP`, or unmount. Intentionally started autonomous missions (`karv2 mission start`) run onboard without requiring an active laptop/SSH session.
