# KarV2-Autonomous Operations Guide

## 1. Pre-Flight Read-Only Check

```bash
./scripts/doctor.sh
```
Confirm: no undervoltage (`vcgencmd get_throttled == 0x0`), `/dev/karv2_esp32` and `/dev/karv2_rplidar` resolve to distinct devices, disk free `>= 1 GiB`, and `config/robot_profile.yaml` loads cleanly.

## 2. Bringup Modes (All Start DISARMED)

- **Bench / Calibration (wheels lifted, motor power off for G2 or cutoff ready for G3/G4)**:
  ```bash
  ./scripts/bringup.sh --mode bench
  ```
- **SLAM Mapping (supervised manual drive after G3/G4/G5)**:
  ```bash
  ./scripts/bringup.sh --mode mapping
  # Save map when done:
  ros2 run karv2_tools karv2 map save field_survey_01
  ```
- **Localization + Nav2 Ready (saved map, disarmed)**:
  ```bash
  ./scripts/bringup.sh --mode localize --map maps/field_survey_01.yaml
  ```
- **Competition Mission (surveyed & approved profile only)**:
  ```bash
  ./scripts/bringup.sh --mode mission --map maps/field_survey_01.yaml --mission-profile config/mission_surveyed.yaml
  # Operator check & explicit start:
  ros2 run karv2_tools karv2 mission check --mission-profile config/mission_surveyed.yaml
  ros2 run karv2_tools karv2 mission start --confirm
  ```
- **Software-Only Deterministic Simulation**:
  ```bash
  ./scripts/bringup.sh --mode sim
  ```

## 3. TUI, Recording & Supervised Systemd Services

- Launch calibration & diagnostics TUI: `./scripts/calibrate.sh` (Ctrl+X triggers emergency STOP; closing TUI stops manual/bench motion while leaving intentionally launched autonomous missions running onboard).
- Record bounded diagnostic rosbag: `ros2 run karv2_tools karv2 record start --duration-s 120`.
- Enable disarmed non-motion startup on Pi boot:
  ```bash
  sudo systemctl enable --now karv2-agent.service karv2-base.service
  ```
