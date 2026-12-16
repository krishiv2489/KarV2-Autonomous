# KarV2-Autonomous Acceptance Gates (G0–G8)

All gates report `PASS`, `FAIL`, or `NOT RUN` with concrete command/measurement evidence. No autonomous ground motion before G3/G4; no competition mission before G5–G8.

| Gate | Description | Status | Required Evidence |
|---|---|---|---|
| **G0** | Source & legacy repo preservation; OS/arch/serial/dep lock | **PASS (Host)** / **PENDING (Pi)** | Legacy repos untouched; `karv2.repos` pinned; Pi 5 hardware check pending |
| **G1** | ESP-IDF 5.5 ESP32 firmware build + host colcon build + unit/integration tests | **PASS** | Native C ASan/UBSan tests, 7-pkg ROS 2 Jazzy colcon build & 20 colcon/ctest results (0 errors/failures), Nav2 bringup/mapping/fault-injection E2E tests, full 8-checkpoint simulation (`tests/test_e2e_full_course.py`) with PARK/DONE + STOP latch, ESP-IDF 5.5 (`espressif/idf:v5.5.7`) `karv2_autonomous_mcu.bin` (`364,320 B`, SHA-256 recorded in `artifacts/firmware_manifest.json`) |
| **G2** | Logic bringup (motor power disconnected): authorized flash, safe boot, Agent discovery, IMU/PCNT/LiDAR/TF | **NOT RUN** | Requires physical ESP32 + RPLIDAR + Pi; zero outputs on boot/reboot/disconnect |
| **G3** | Lifted powered bench: wheel direction/polarity, finite test/cancel, STOP & watchdog latency, physical cutoff & no-restart | **NOT RUN** | Requires physical bench & independent cutoff verification |
| **G4** | Measured PPR/IMU/geometry calibration, closed-loop RPM control & stall stop | **NOT RUN** | Multi-sample PPR spread `<5%`, step response logs, NVS readback |
| **G5** | Supervised flat ground crawl: travel/turn error, braking distance, slip, obstacle stop, thermal/power health | **NOT RUN** | Measured error vs tape, `vcgencmd get_throttled == 0x0` |
| **G6** | Mapping & localization accuracy, TF integrity, Nav2 goals, sensor-loss stop, boundary geofence | **NOT RUN** (Sim E2E verified) | Live AMCL/SLAM map & pose accuracy check |
| **G7** | Physically inspected ramp (`+150 mm`) & uneven (`30 mm`) supervised crawl test | **NOT RUN** | Traction, clearance, pitch/roll stability, LiDAR scan tilt check |
| **G8** | Full course repeat runs (`NAV_STOP`, box avoid, terrain, `STOP_ACTION`, `PARK/FINISH`) | **NOT RUN** | Surveyed & approved mission profile + full run rosbags |
