# KarV2 Non-Actuating Commissioning Procedure

This procedure is for logic, serial, sensor, TF, and calibration evidence only. It does not authorize firmware flashing, motor-power connection, wheel motion, mission approval, or ground operation.

Before starting any command in this document:

- Keep the motor battery/electronics motor-power path physically disconnected for G2, or keep the independently verified cutoff open and locked out for later gates.
- Do not connect a motor driver enable line to a live supply while performing logic bringup.
- Keep the ESP32 firmware in its safe boot/disarmed state. Software `STOP` is not physical proof of motor isolation.
- Do not change `config/mission_igvc_draft.yaml` to `approved: true`.
- Record unknown values as `UNKNOWN`; do not invent encoder PPR, battery voltage, inhibit state, or sensor identity.

## 1. Pi and serial inventory

On the Pi:

```bash
cd /home/krishiv/KarV2-Autonomous
source /opt/ros/jazzy/setup.bash
source /home/krishiv/uros_ws/install/setup.bash
source ros_ws/install/setup.bash
export ROS_DOMAIN_ID=0                 # verified native Agent DDS domain
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

./scripts/doctor.sh --offline --json
lsusb
ls -l /dev/serial/by-id /dev/serial/by-path /dev/ttyUSB* /dev/ttyACM* /dev/karv2_* 2>&1 || true
```

For a machine-readable record run `./scripts/doctor.sh --offline --json > doctor.json`.
The offline path needs Python 3 and PyYAML. It reads profiles and host metadata without
opening a serial port, starting ROS or invoking Docker. Human-readable host details
go to stderr. The file contains one JSON object.

- `offline: true` means no live controller state has been checked.
- `checks.serial_devices.identity` is `UNKNOWN` when either link is missing.
  `DISTINCT` checks only that the devices differ. Verify their actual roles separately.
  `CONFLICT` or `ERROR` requires investigation before serial bringup.
- Exit zero means the inventory ran with parseable profiles, adequate disk space
  and no detected serial conflict. Missing adapters, uncalibrated encoders and
  the intentionally blocked draft mission are possible. This result never authorizes motion.
- A live report suppresses stale MCU and supervisor values. Missing readings remain unknown.

Do not identify devices by `/dev/ttyUSB0` alone. For every attached adapter, record the persistent path, USB vendor/product, serial, and physical port:

```bash
for dev in /dev/ttyUSB* /dev/ttyACM*; do
  [ -e "$dev" ] || continue
  echo "=== $dev ==="
  udevadm info --query=property --name="$dev"
  udevadm info --attribute-walk --name="$dev" | grep -E 'ATTRS\{(idVendor|idProduct|serial)\}|KERNELS=='
done
```

The ESP32 and RPLIDAR must resolve to distinct devices before either is opened. Install and reload `udev/99-karv2-devices.rules` only after the real identifiers or physical USB-port paths have been recorded and reviewed.

## 2. Native micro-ROS Agent, no serial session yet

Verify the installed Agent without opening a device:

```bash
ros2 pkg prefix micro_ros_agent
file "$(ros2 pkg prefix micro_ros_agent)/lib/micro_ros_agent/micro_ros_agent"
ros2 run micro_ros_agent micro_ros_agent serial --help
```

For the first physical logic bringup, with motor power still disconnected, start the Agent in a terminal. Substitute only the persistent ESP32 path identified above:

```bash
ros2 run micro_ros_agent micro_ros_agent serial \
  --dev /dev/karv2_esp32 \
  --baudrate 460800 \
  --verbose 4
```

This command should be used only after the ESP32 has been physically identified and the motor-power disconnect is verified. It must not be treated as proof that the motors are safe or that the physical inhibit is released.

In a second terminal, still disarmed:

```bash
ros2 node list
ros2 topic list | sort
ros2 topic echo /karv2/mcu/status --once
ros2 topic echo /karv2/mcu/wheel_state --once
ros2 topic echo /karv2/mcu/imu --once
```

Expected logic-only observations are a stable MCU `boot_id`, `state` equal to `DISARMED` or `STOP_LATCHED`, `motor_output_ready`/sensor readiness fields, and truthful `physical_inhibit`. With the current firmware image, `CONFIG_KARV2_INHIBIT_GPIO_ENABLED` is disabled, so `physical_inhibit=UNKNOWN` is expected until a verified feedback circuit is built and a separately authorized firmware candidate is prepared.

## 3. Read-only ESP32 identity and recovery preparation

These commands read the chip and do not write firmware:

```bash
ESP=/dev/serial/by-id/<exact-esp32-persistent-id>
esptool.py --chip esp32 --port "$ESP" chip_id
esptool.py --chip esp32 --port "$ESP" flash_id
```

Before any authorized flash, use the repository procedure, which probes the actual flash size and saves the complete image, partition table, NVS, PHY-init partition, factory app slot, and SHA-256 files before writing:

```bash
./scripts/flash_esp32.sh \
  --port "$ESP" \
  --motor-power-disconnected \
  --confirm-flash-this-candidate
```

The command above is intentionally not run by this procedure. The flags require current operator confirmation, and the physical motor-power disconnect must be verified independently. Never erase NVS to solve a configuration problem.

## 4. IMU-only validation

With the rover stationary and the Agent/bringup running, inspect the raw and converted IMU streams:

```bash
ros2 topic echo /karv2/mcu/imu --once
ros2 topic echo /imu/data_raw --once
ros2 topic hz /karv2/mcu/imu --window 20
```

Record the actual `imu_identity` and `imu_address`. The firmware accepts WHO_AM_I `0x70` at address `0x68` or `0x69`, or `0x68` for MPU6050-compatible hardware. Do not mark the IMU validated from a topic name alone. Confirm the stationary gravity vector and sample validity before calibration.

## 5. Encoder-only validation

Static telemetry, with no motor command, is safe to inspect:

```bash
ros2 topic echo /karv2/mcu/wheel_state --once
ros2 topic hz /karv2/mcu/wheel_state --window 20
```

Confirm four `encoder_valid` fields and record the four starting counts. Single-channel encoders cannot prove direction while coasting or during external motion; a `DIR_UNKNOWN` result is correct in that situation.

For measured PPR, after G2 logic validation and with the chassis secured, use actual wheel turns and actual telemetry:

```bash
./scripts/calibrate.sh encoder --wheel ALL --samples 3
```

Mark one physical reference on each wheel, capture each start count, rotate the wheel through a measured number of complete revolutions, capture the end count, and keep the resulting per-wheel spread below 5%. Review the staged YAML diff and backup before committing. The tool must be allowed to reject non-positive deltas; never replace a missing reading with a nominal PPR.

## 6. RPLIDAR-only validation

After the persistent RPLIDAR path is identified and with the rover still disarmed:

```bash
./scripts/bringup.sh --mode bench \
  --mcu-port /dev/karv2_esp32 \
  --mcu-baud 460800 \
  --lidar-port /dev/karv2_rplidar \
  --launch-agent false --launch-lidar true
```

The bringup starts disarmed and does not authorize wheel motion. Verify the scan stream and frame:

```bash
ros2 node list | sort
ros2 topic echo /scan --once
ros2 topic hz /scan --window 20
ros2 topic info /scan -v
ros2 run tf2_ros tf2_echo base_link laser
```

The RPLIDAR serial baud is `115200`; the ESP32 micro-ROS UART is `460800`. Do not swap those values. If `/scan` is absent or stale, stop the stack and correct serial ownership before any further test.

## 7. TF and supervisor readiness checks

These commands observe the graph only:

```bash
ros2 topic echo /karv2/supervisor/status --once
ros2 run tf2_ros tf2_echo map odom
ros2 run tf2_ros tf2_echo odom base_footprint
ros2 run tf2_ros tf2_echo base_footprint base_link
ros2 run tf2_ros tf2_echo base_link laser
ros2 run tf2_ros tf2_echo base_link imu_link
ros2 run tf2_tools view_frames
```

There must be one authority for each dynamic TF edge. `map -> odom` belongs to localization/SLAM and `odom -> base_footprint` belongs to the wheel/filtered odometry chain; do not start a second publisher to make a missing edge appear healthy. The supervisor must remain `armed=false` and must not pass the live autonomy gate while `physical_inhibit` is `UNKNOWN`.

To request a software stop before shutting down the ROS graph:

```bash
./scripts/stop.sh
```

This is bookkeeping and a command-path check only. Verify the physical cutoff independently before touching wheels or wiring.

## 8. IMU, geometry, and PID calibration sequence

Keep the rover stationary for IMU calibration:

```bash
./scripts/calibrate.sh imu --duration-s 5.0
```

Accept the result only when the measured gravity norm is within the tool’s bounds, the gravity vector is aligned with the mounted +Z axis, and gyro variance is reasonable. Record the real mount orientation in `sensors.imu.rpy_rad` if required.

After PPR is measured, use actual tape-measured distance and actual physical turns:

```bash
./scripts/calibrate.sh geometry --measured-distance-m 2.000
./scripts/calibrate.sh geometry --turns 2.0
```

These operations require the appropriate later physical gate and a controlled, measured chassis movement. They must not be run with provisional PPR or guessed dimensions. Stop the current graph and rerun the appropriate `./scripts/bringup.sh` command after accepting geometry changes so URDF, `karv2_base`, and Nav2 reload the same profile. There is no `restart_nav_and_urdf` shell command.

PID step tests are powered-wheel tests and are not part of non-actuating commissioning. They require a lifted, secured chassis, an independently verified cutoff, explicit operator authorization, and a finite single-wheel command:

```bash
./scripts/calibrate.sh pid --wheel FL --target-rpm 40.0 \
  --duration-ms 1500 --run-test --confirm
```

Do not execute that command until the G3/G4 physical prerequisites are explicitly satisfied.
