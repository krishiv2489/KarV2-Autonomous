# KarV2-Autonomous Installation & Build Guide

## 1. Blank Raspberry Pi 5 (Ubuntu Server 24.04 Noble ARM64) Setup

1. Flash **Ubuntu Server 24.04 LTS (64-bit ARM64)** to microSD/NVMe and ensure a rated **5 V / 5 A USB-C PSU**.
2. Copy this repository to the selected Pi path. For the current Pi target use `./scripts/deploy_pi.sh --host krishiv@krishiv-pi.local --remote-dir /home/krishiv/KarV2-Autonomous`; review the pre-deploy backup before using `--sync-profile`.
3. Inspect the dry-run setup plan, then run the idempotent installer after authorizing its system changes:
   ```bash
   ./scripts/bootstrap_pi.sh --dry-run
   ./scripts/bootstrap_pi.sh
   ```
   This configures the official ROS 2 Jazzy `ros2-apt-source`, installs `ros-jazzy-ros-base`, Nav2, SLAM Toolbox, `robot_localization`, `rosbag2`, and the Fast DDS RMW used by the deployed runtime; builds the native Jazzy `micro_ros_agent` in `~/uros_ws`; creates `.venv` (`--system-site-packages`) with Textual; installs `udev/99-karv2-devices.rules`; configures bounded journald (`200M`); and installs disarmed systemd services. The script performs privileged apt, group, udev, journald, and systemd changes, so inspect the dry-run and authorize those changes explicitly.
   On the current Pi target, `rosdep check` passed and the native Agent is installed at `~/uros_ws/install/micro_ros_agent`; `ros2 pkg prefix micro_ros_agent` and transport-specific help were verified. The privileged system integration (dialout group, udev aliases, journald limit, and systemd units) remains unapplied until explicitly authorized. On a fresh target, inspect the dry-run and authorize any missing apt dependencies before treating the Agent as runtime evidence.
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
- The deployed scripts default to `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, which is present in the target’s headless Jazzy install; override it only when the selected RMW package is installed and verified.
- Toolchain pins:
  - `Slamtec/sllidar_ros2`: commit `34300099fadfc772965962dec837bf436706188f` (`ros_ws/karv2.repos`)
  - `micro-ROS/micro_ros_espidf_component`: Jazzy commit `5cd71f525eedc1e59a48e3a12184ba75b60b05b7`
  - ESP-IDF: `v5.5.7` (`espressif/idf:v5.5.7`), target `esp32`, custom transport `RMW_UXRCE_TRANSPORT=custom`
