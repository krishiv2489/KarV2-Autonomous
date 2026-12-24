# Pre-commissioning review · 24 December 2026

**Hold powered commissioning.** This review covers software built on the PR #12 snapshot at
`a252f6843cfdf148495c6b6e1fc618676ad57923`. It includes no device interaction. Use the
[PR checks](https://github.com/krishiv2489/KarV2-Autonomous/pull/13/checks) for the exact revision under review.
The branch includes #12 so the bridge and firmware contracts can run together.

## What changed and how to check it

| Failure or risk | Change | Regression evidence |
| --- | --- | --- |
| Disarming or losing the agent could clear an existing STOP | Preserve the latch until explicit clear. Reject clearing persistent hardware faults. Contradictory requests prioritize STOP. | `test_stop_survives_disarm_and_disconnect` failed on the old core. The isolated supervisor test also disarms after STOP. Service conflict handling still needs target verification. |
| A short command lease could become 300 ms | Reject 0–49 ms without advancing sequence or receipt time. Cap longer leases at the configured watchdog. | `test_lease_never_extends_a_short_request`, `test_lease_expiry_in_every_motion_mode` |
| A software zero could precede the physical zero command | Force zero under the output lock and start reversal timing after a successful driver write. Latch PWM failure and sensor task startup failure. | `test_arm_watchdog_reversal_and_stop` covers the core only. Scope timing, driver failure and task startup on the target remain UNKNOWN. |
| Unknown config operations fell through to RAM writes | Allow only stage, commit and reset. Check wire constants at build time. Sim checks gain bounds and tracks staged versus committed configuration. | `test_config_write_allowlist` covers all 256 codes. `test_sim_mcu_and_base_supervisor_end_to_end` checks invalid writes and unchanged revision. |
| Arm rejection codes were displayed as unrelated gate reasons | Translate enums, verify reply identity and invalidate local authority on clear. Sim also checks owner, mode, session, lease and STOP. | `test_sim_mcu_and_base_supervisor_end_to_end` in isolated domain 94. Delayed and reordered physical replies remain unverified. |
| Approval string and invalid trigger names could pass live checks | Require boolean approval, surveyed origin, operator start, permitted prior map, recognized sign mode and bounded numeric input. The existing launch uses a prior map. Other starting or mapping rules need separate implementation. | `test_live_profile_rejects_ambiguous_approval_and_unsafe_rules`, `test_canonical_robot_and_draft_mission_profiles` |
| A padded frame could terminate the sign detector | Decode by row stride, reject malformed input, reset detection history on invalid images and allow best-effort camera publishers. | `test_image_stride_and_invalid_payloads`, `test_stop_sign_opencv_detector_synthetic_frame`. The detector checks red octagons. It cannot establish sign meaning or field accuracy. |
| Valid Gazebo IMU samples vanished and pre-status data could come from a different boot | Represent missing simulated temperature as null and discard inconsistent controller samples. | `test_gazebo_imu_without_thermometer`, `test_boot_and_fault`, `test_nonfinite_and_invalid_imu` |

## Verification scope

An automated pass covered the 222 tracked entries before adding this report, including
25,258 text lines, the interface symlink and three binary assets. Checks included Python compilation,
shell and JavaScript parsing, YAML, XML, JSON, CSS, HTML local assets, image decoding and PDF extraction.
Manual review focused on safety, API, perception and telemetry boundaries. Syntax checks cannot
prove behavior, and the review did not exhaustively exercise every path, ROS launch or browser.

Local results include 74 offline Python cases, 14 bridge tests, the navigation, replay and odometry
checks, paired loopback browser tests and Studio at 1360×850, 1024×768, 390×844 and 320×690.
The native suite passed with GCC static analysis and in a separate ASan/UBSan build.
These suites overlap with CI. Do not add their totals together.

From the repository root on a disconnected development host with the test dependencies installed:

```bash
python3 scripts/generate_motion_profile.py --check
gcc -std=c11 -Wall -Wextra -Werror -g -fno-omit-frame-pointer -fsanitize=address,undefined -no-pie -Ifirmware/core/include firmware/core/src/*.c firmware/tests/test_control_core.c -lm -o /tmp/kv2core
ASAN_OPTIONS=detect_leaks=0 /tmp/kv2core
export PYTHONPATH=ros_ws/src/karv2_base:ros_ws/src/karv2_tools:ros_ws/src/karv2_gazebo:ros_ws/src/karv2_mission
python3 -m pytest -q ros_ws/src/karv2_gazebo/test ros_ws/src/karv2_base/test ros_ws/src/karv2_tools/test/test_imu_capture.py ros_ws/src/karv2_mission/test --ignore=ros_ws/src/karv2_base/test/test_base_ros_integration.py
bash apps/mission-control/tests/check.sh
(cd apps/mission-control && node tests/paired.cjs && node tests/studio.cjs)
```

Browser checks require Playwright and Chromium. Keep ROS graph tests in the isolated CI container without
serial devices or a hardware agent. The dashboard is read-only. Demo and simulated data are unsuitable
as evidence for the real rover.

## Commissioning blockers

- The handoff describes a previously calibrated controller. The checked-in live profile still has uncalibrated PPR. The device revision, calibration, wiring and loaded RPM envelope are UNKNOWN. Do not copy lifted measurements into the live profile.
- Connector integrity, Pi power under load, fusing, independent cutoff, GPIO4 feedback and no-restart behavior are UNKNOWN. Follow [commissioning](COMMISSIONING.md) and [safety](SAFETY.md) only after separate authorization.
- Physical PWM timing, encoder faults, IMU identity, bias and rate, ranging, camera stream, LiDAR transforms and link loss are UNKNOWN. ESP-IDF builds do not test those properties.
- Keep the 35% ceiling, 300 ms maximum watchdog, 80 ms minimum reversal interval, 600 ms maximum tracking timeout and existing startup allowance. Keep live mission approval false. No on-ground autonomy acceptance is implied.
