# KarV2-Autonomous

Integrated autonomy-first ROS 2 Jazzy + micro-ROS ESP-IDF 5.5 competition stack for the KarV2 four-wheel skid-steer rover, targeting **Raspberry Pi 5 (4 GB, Ubuntu Server 24.04 ARM64, ROS 2 Jazzy)** and **ESP32S NodeMCU ESP-WROOM-32**.

## Key Architecture Principles

- **Autonomy-first over wired USB**: ESP32 runs FreeRTOS + micro-ROS XRCE-DDS over UART0 (`460800` baud default; `115200` supported at reduced rates) connected via USB to the Pi 5 `micro_ros_agent`. No Wi-Fi/AP/HTTP control in the competition loop.
- **Single-authority fail-closed safety**:
  - ESP32 `motor_task` (100 Hz) is the sole writer of GPIO23 (`EN`) and 20 kHz LEDC PWM, enforcing safe boot (`EN=0`, all PWM=0), bounded command leases (`<= 350 ms` watchdog), `>= 80 ms` zero reversal deadtime, slew limiting, closed-loop stall fault latching, and `STOP` precedence.
  - `karv2_base_node` is the sole ROS 2 authority sending `/karv2/mcu/wheel_command`, gating motion on MCU readiness, calibration completeness, IMU tilt, scan freshness, TF availability, and slip checks.
  - Nav2 outputs follow a single chain: `/cmd_vel_nav -> velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel_safe -> karv2_base_node -> /karv2/mcu/wheel_command`.
- **Single canonical configuration**: `config/robot_profile.yaml` (units, bounds, origin tags, revisioned NVS persistence) and `config/mission_igvc_draft.yaml` (`approved: false` until surveyed on the competition course).
- **One bringup, one CLI/TUI**: `./scripts/bringup.sh --mode {bench,mapping,localize,mission,sim}` and `karv2` CLI + Textual TUI (`./scripts/calibrate.sh`).

## Repository Layout

- `firmware/`: Native ESP-IDF 5.5 + `micro-ROS/micro_ros_espidf_component` (Jazzy) firmware + pure-C unit-tested `core/` modules.
- `ros_ws/src/`:
  - `karv2_interfaces`: Frozen fixed-size `.msg`/`.srv` contracts shared identically by ESP32 firmware and ROS 2 Jazzy.
  - `karv2_description`: REP-103/REP-105 URDF/Xacro (`map -> odom -> base_footprint -> base_link -> laser/imu_link`).
  - `karv2_base`: `karv2_base_node` supervisor + `karv2_sim_mcu_node` deterministic virtual MCU/course LiDAR.
  - `karv2_bringup`: Unified launch + verified Jazzy configs (`sllidar_a1m8.yaml`, `ekf.yaml`, `slam_toolbox.yaml`, `nav2_params.yaml`).
  - `karv2_mission`: Competition mission state machine (`BOOT` -> `DONE`/`ABORT_FAULT`), Nav2 `NavigateToPose` client, optional OpenCV STOP-sign detector.
  - `karv2_tools`: `karv2` CLI (`doctor`, `status`, `stop`, `arm`, `motor-test`, `calibrate`, `config`, `map`, `mission`, `record`, `tui`).
- `config/`: Canonical typed profiles & JSON schemas.
- `scripts/`: `bootstrap_pi.sh`, `build_all.sh`, `deploy_pi.sh`, `doctor.sh`, `flash_esp32.sh`, `bringup.sh`, `stop.sh`, `calibrate.sh`, `test_all.sh`.
- `deploy/` & `udev/`: Systemd services (disarmed non-motion startup) and persistent serial udev rules.
- `docs/`: Full engineering, safety, calibration, operations, acceptance, recovery, and runbook documentation.
- `STATUS.md`: Honest current build, test, and hardware gate status.

## Quickstart

```bash
# 1. Build & run all offline/simulation verification tests
./scripts/build_all.sh --mode all
./scripts/test_all.sh

# 2. Run deterministic full-stack software simulation (no hardware serial opened)
./scripts/bringup.sh --mode sim

# 3. Inspect operational quick-reference
cat docs/RUNBOOK.md
```
