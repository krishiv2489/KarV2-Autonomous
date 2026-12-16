# KarV2-Autonomous Installation & Build Guide

## 1. Blank Raspberry Pi 5 (Ubuntu Server 24.04 Noble ARM64) Setup

1. Flash **Ubuntu Server 24.04 LTS (64-bit ARM64)** to microSD/NVMe and ensure a rated **5 V / 5 A USB-C PSU**.
2. Copy this repository to `/home/karv2/KarV2-Autonomous` (or via `./scripts/deploy_pi.sh --host karv2@<pi-ip>`).
3. Inspect the dry-run setup plan, then run the idempotent installer:
   ```bash
   ./scripts/bootstrap_pi.sh --dry-run
   ./scripts/bootstrap_pi.sh
   ```
   This configures the official ROS 2 Jazzy `ros2-apt-source`, installs `ros-jazzy-ros-base`, Nav2, SLAM Toolbox, `robot_localization`, `rosbag2`, builds the native Jazzy `micro_ros_agent` in `~/uros_ws`, creates `.venv` (`--system-site-packages`) with Textual, installs `udev/99-karv2-devices.rules`, configures bounded journald (`200M`), and installs disarmed systemd services.
4. Log out and back in so `dialout` group membership takes effect.
5. Pin persistent serial aliases in `/etc/udev/rules.d/99-karv2-devices.rules` using `ls -l /dev/serial/by-id/` and `udevadm info -a -n /dev/ttyUSB*` so ESP32 (`/dev/karv2_esp32`) and RPLIDAR (`/dev/karv2_rplidar`) never collide.

## 2. Building on Laptop or Raspberry Pi

```bash
# Build native firmware C tests + ROS 2 Jazzy workspace (incl. pinned Slamtec sllidar_ros2)
./scripts/build_all.sh --mode host-tests
./scripts/build_all.sh --mode ros

# Build ESP32 firmware (ESP-IDF 5.5 + micro_ros_espidf_component Jazzy; clean shell without ROS)
./scripts/build_all.sh --mode firmware
```

- On Raspberry Pi 5 (4 GB), `build_all.sh` defaults to `--workers 2` to avoid memory/thermal throttling.
- Toolchain pins:
  - `Slamtec/sllidar_ros2`: commit `34300099fadfc772965962dec837bf436706188f` (`ros_ws/karv2.repos`)
  - `micro-ROS/micro_ros_espidf_component`: Jazzy commit `5cd71f525eedc1e59a48e3a12184ba75b60b05b7`
  - ESP-IDF: `v5.5.7` (`espressif/idf:v5.5.7`), target `esp32`, custom transport `RMW_UXRCE_TRANSPORT=custom`
