# KarV2-Autonomous Copy-Paste Operational Runbook

## 1. Offline Build & Regression Verification (Laptop / Pi)
```bash
cd ~/KarV2-Autonomous
./scripts/build_all.sh --mode all
./scripts/test_all.sh
```

## 2. Deterministic Simulation Verification (Zero Physical Hardware)
```bash
# Terminal 1: Launch disarmed full Nav2 + EKF + AMCL + Mission stack in sim
./scripts/bringup.sh --mode sim

# Terminal 2: Inspect readiness and trigger simulated run
ros2 run karv2_tools karv2 mission status
ros2 run karv2_tools karv2 mission start --confirm
# Abort & latch STOP at any time:
./scripts/stop.sh
```

## 3. Blank Pi 5 Provisioning & Deploy
```bash
# On laptop:
./scripts/deploy_pi.sh --host karv2@<PI_IP> --dry-run
./scripts/deploy_pi.sh --host karv2@<PI_IP>

# On Pi 5 (Ubuntu Server 24.04 ARM64):
cd ~/KarV2-Autonomous
./scripts/bootstrap_pi.sh
./scripts/build_all.sh --mode ros
./scripts/doctor.sh
```

## 4. Authorized Bench & Calibration Sequence (Motor Power Rules Apply!)

For the complete read-only serial, Agent, IMU, encoder, LiDAR, TF, recovery, and gated calibration sequence, see `docs/COMMISSIONING.md`.

```bash
# Flash ESP32 ONLY with motor battery physically disconnected:
./scripts/flash_esp32.sh --port /dev/serial/by-id/<ESP32_ID> --motor-power-disconnected --confirm-flash-this-candidate

# Launch disarmed bench stack:
./scripts/bringup.sh --mode bench

# Launch TUI or calibrate headless:
./scripts/calibrate.sh
./scripts/calibrate.sh encoder --wheel ALL --samples 3
./scripts/calibrate.sh imu --duration-s 5.0
```

## 5. Mapping & Live Mission
```bash
./scripts/bringup.sh --mode mapping
ros2 run karv2_tools karv2 map save course_map_01

./scripts/bringup.sh --mode mission --map maps/course_map_01.yaml --mission-profile config/mission_surveyed.yaml
ros2 run karv2_tools karv2 mission check --mission-profile config/mission_surveyed.yaml
ros2 run karv2_tools karv2 mission start --confirm
./scripts/stop.sh
```
