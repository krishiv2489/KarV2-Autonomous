# KarV2-Autonomous Pre-Commissioning and Supervised Runbook

This is the copy-paste sequence for the Raspberry Pi 5 target. It is intentionally explicit about serial ownership and physical gates. It does not authorize firmware flashing, NVS erasure, motor-power connection, wheel motion, or live autonomy.

## Current handoff state

- Target: `krishiv@krishiv-pi.local`, repository `/home/krishiv/KarV2-Autonomous`.
- ESP32 endpoint: `/dev/karv2_esp32` at `460800` baud. The native Agent may already own this device; never start a second Agent on the same port.
- RPLIDAR endpoint: `/dev/karv2_rplidar` must be verified before LiDAR bringup. If it is absent, keep LiDAR launch disabled and record the state as `NOT PRESENT`.
- Keep traction power disconnected. The MCU must remain `DISARMED`; `physical_inhibit=UNKNOWN` is not a permission to proceed.
- `config/mission_igvc_draft.yaml` remains `approved: false` and is not a live mission profile.

## 1. Pi preflight and environment

```bash
ssh krishiv@krishiv-pi.local
cd /home/krishiv/KarV2-Autonomous
set +u
source /opt/ros/jazzy/setup.bash
source /home/krishiv/uros_ws/install/setup.bash
source /home/krishiv/KarV2-Autonomous/ros_ws/install/setup.bash
set -u
export ROS_DOMAIN_ID=0                 # verified native Agent DDS domain
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

./scripts/doctor.sh --offline --json
lsusb
ls -l /dev/serial/by-id /dev/serial/by-path /dev/ttyUSB* /dev/ttyACM* /dev/karv2_* 2>&1 || true
ros2 pkg prefix micro_ros_agent
ros2 run micro_ros_agent micro_ros_agent serial --help
```

Record persistent USB paths and serial identities before assigning or changing udev aliases. Do not infer the LiDAR identity from `/dev/ttyUSB0` while the ESP32 is attached.

## 2. Agent and read-only MCU checks

Start exactly one Agent, only if one is not already running:

```bash
ros2 run micro_ros_agent micro_ros_agent serial \
  --dev /dev/karv2_esp32 --baudrate 460800 --verbose 4
```

In another terminal, source the same environments and observe only:

```bash
ros2 node list | sort
ros2 topic echo /karv2/mcu/status --once
ros2 topic echo /karv2/mcu/wheel_state --once
ros2 topic echo /karv2/mcu/imu --once
ros2 run karv2_tools karv2 diagnostics --duration-s 10
```

Expected logic-only state is a stable MCU boot ID, `DISARMED` or `STOP_LATCHED`, valid sensor fields, and no fabricated calibration. This proves ROS transport and telemetry only; it does not prove the corrected firmware image hash or physical motor isolation.

## 3. Non-actuating bench graph

When an external Agent owns the ESP32 port, disable the launch file's Agent. With no RPLIDAR path, also disable LiDAR:

```bash
./scripts/bringup.sh --mode bench \
  --mcu-port /dev/karv2_esp32 --mcu-baud 460800 \
  --launch-agent false --launch-lidar false
```

After a verified RPLIDAR persistent path exists, use:

```bash
./scripts/bringup.sh --mode bench \
  --mcu-port /dev/karv2_esp32 --mcu-baud 460800 \
  --lidar-port /dev/karv2_rplidar \
  --launch-agent false --launch-lidar true
ros2 topic echo /scan --once
ros2 topic hz /scan --window 20
ros2 run tf2_ros tf2_echo base_link laser
```

There must be one Agent and one publisher for each dynamic TF edge. Keep `armed=false`; a software `STOP` is not physical cutoff proof. Shut the graph down with `Ctrl-C` or `./scripts/stop.sh` when the command path itself must be checked.

## 4. Calibration evidence sequence

Do not run the following until the corresponding physical gate has been explicitly authorized. The commands require real observations and will reject stale or invalid data.

```bash
# Static/read-only stream and rate check
ros2 run karv2_tools karv2 diagnostics --duration-s 10 --require-scan

# Gated wheel/encoder measurement; repeated actual wheel turns only
./scripts/calibrate.sh encoder --wheel ALL --samples 3

# Gated stationary IMU capture; keep the rover still
./scripts/calibrate.sh imu --duration-s 5.0

# Gated measured roll and in-place rotation
./scripts/calibrate.sh geometry --measured-distance-m 2.000
./scripts/calibrate.sh geometry --turns 2.0

# Gated lifted-wheel step response only
./scripts/calibrate.sh pid --wheel FL --target-rpm 40.0 \
  --duration-ms 1500 --run-test --confirm
```

Review the YAML diff and the automatic backup under `config/backups/` after every accepted calibration. Syncing profile values to the MCU is a disarmed, deliberate operation and must be read back and matched:

```bash
ros2 run karv2_tools karv2 config sync-mcu
ros2 run karv2_tools karv2 status
```

After geometry changes, stop the graph and rerun the appropriate bringup command so URDF, base, and Nav2 reload the same profile. There is no `restart_nav_and_urdf` shell command.

## 5. Mapping and localization (after sensors are present)

Mapping is still disarmed, but it requires a verified LiDAR path and a stable scan/TF graph:

```bash
./scripts/bringup.sh --mode mapping \
  --mcu-port /dev/karv2_esp32 --mcu-baud 460800 \
  --lidar-port /dev/karv2_rplidar \
  --launch-agent false --launch-lidar true
ros2 run karv2_tools karv2 record start --duration-s 120
ros2 run karv2_tools karv2 map save field_survey_01
```

Review the saved map and TF authority before localization. A map generated from the draft simulation is not a field-surveyed competition map.

## 6. Stop and failure handling

For any stale stream, missing TF, unexpected MCU state, Agent conflict, serial identity ambiguity, or physical safety uncertainty:

```bash
./scripts/stop.sh
```

Then stop the ROS graph, leave traction disconnected, and record the exact topic/Agent/device evidence. Do not clear a STOP latch, arm, or retry a motor test until the cause and physical gate are reviewed. A missing `/dev/karv2_rplidar` is a hardware-inventory blocker, not a baud-rate experiment.

## 7. Evidence to capture for the morning handoff

Capture command output and timestamps for: `doctor --offline --json`, persistent serial paths, Agent command/PID ownership, `karv2 diagnostics`, MCU `DISARMED` status, ROS package build/test report, profile SHA-256, and any calibration backup/diff. Mark each gate separately as `PASS`, `NOT RUN`, or `UNKNOWN`; do not convert simulation, source, build, flashed-image, or connected-device evidence into physical acceptance.
