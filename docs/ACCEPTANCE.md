# KarV2-Autonomous Acceptance Gates (G0–G8)

All gates report `PASS`, `FAIL`, or `NOT RUN` with concrete command/measurement evidence. No autonomous ground motion before G3/G4; no competition mission before G5–G8.

| Gate | Description | Status | Required Evidence |
|---|---|---|---|
| **G0** | Source & legacy repo preservation; OS/arch/serial/dep lock | **PASS (Host + Pi software preflight)** / **PENDING (physical wiring/Agent)** | Legacy repos untouched; `karv2.repos` pinned; Pi 5 SSH/ARM64/ROS/storage/serial doctor passed. Native Agent source setup is present but its build awaits explicitly privileged `flex`, `bison`, `libncurses-dev`, and `clang-tidy`. |
| **G1** | ESP-IDF 5.5 ESP32 firmware build + host/Pi colcon build + unit/integration tests | **PASS (software/simulation); Pi revalidation pending for current candidate** | Unified report `artifacts/test_reports/20261217T034348Z` from `KARV2_DOCKER_NETWORK=host ./scripts/test_all.sh` passed all seven stages, including 20 ROS tests with 0 errors/failures, sim bringup, mapping/fault E2E, and full course `8/8` in `318.2 s` with PARK/DONE + STOP latch. The ESP-IDF 5.5 (`espressif/idf:v5.5.7`) `karv2_autonomous_mcu.bin` is `364,320 B` with SHA-256 recorded in `artifacts/firmware_manifest.json`. The optional host-network override is only for the Dockerized host runner; this remains host evidence, not ARM64/Pi evidence. The ARM-keepalive, CLI discovery, and 60 s E2E readiness fixes are not yet redeployed because SSH to `karv2` is unavailable; the latest deployed Pi candidate’s failed sim gate remains recorded in `STATUS.md`. |
| **G2** | Logic bringup (motor power disconnected): authorized flash, safe boot, Agent discovery, IMU/PCNT/LiDAR/TF | **NOT RUN** | Requires explicit physical G2 authorization, physical ESP32 + RPLIDAR + Pi wiring, backup-before-flash, and zero outputs on boot/reboot/disconnect |
| **G3** | Lifted powered bench: wheel direction/polarity, finite test/cancel, STOP & watchdog latency, physical cutoff & no-restart | **NOT RUN** | Requires physical bench & independent cutoff verification |
| **G4** | Measured PPR/IMU/geometry calibration, closed-loop RPM control & stall stop | **NOT RUN** | Multi-sample PPR spread `<5%`, step response logs, NVS readback |
| **G5** | Supervised flat ground crawl: travel/turn error, braking distance, slip, obstacle stop, thermal/power health | **NOT RUN** | Measured error vs tape, `vcgencmd get_throttled == 0x0` |
| **G6** | Mapping & localization accuracy, TF integrity, Nav2 goals, sensor-loss stop, boundary geofence | **NOT RUN** (Pi/host Sim E2E verified) | Live AMCL/SLAM map & pose accuracy check |
| **G7** | Physically inspected ramp (`+150 mm`) & uneven (`30 mm`) supervised crawl test | **NOT RUN** | Traction, clearance, pitch/roll stability, LiDAR scan tilt check |
| **G8** | Full course repeat runs (`NAV_STOP`, box avoid, terrain, `STOP_ACTION`, `PARK/FINISH`) | **NOT RUN** | Surveyed & approved mission profile + full run rosbags |
