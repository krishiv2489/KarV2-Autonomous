# KarV2-Autonomous Frozen Interface Contract

All MCU-host interfaces are defined once in `ros_ws/src/karv2_interfaces` and compiled identically by both ROS 2 Jazzy (`colcon`) and ESP-IDF 5.5 (`micro_ros_espidf_component` via `firmware/extra_ros_packages/karv2_interfaces`). All MCU messages use fixed-size primitives (zero heap strings or dynamic arrays).

## 1. Topics

| Topic | Type | Direction | QoS | Rate (Nominal) | Measured CDR Size |
|---|---|---|---|---|---|
| `/karv2/mcu/wheel_command` | `karv2_interfaces/msg/WheelCommand` | Base -> MCU | Reliable | 20 Hz | 48 bytes |
| `/karv2/mcu/wheel_state` | `karv2_interfaces/msg/WheelState` | MCU -> Base | Best Effort | 25 Hz (40 ms) | 160 bytes |
| `/karv2/mcu/imu` | `karv2_interfaces/msg/ImuRaw` | MCU -> Base | Best Effort | 40 Hz (25 ms) | 68 bytes |
| `/karv2/mcu/status` | `karv2_interfaces/msg/McuStatus` | MCU -> Base | Reliable | 4 Hz (250 ms) | 84 bytes |
| `/wheel/odom` | `nav_msgs/msg/Odometry` | Base -> EKF | Reliable | ~25 Hz | — |
| `/imu/data_raw` | `sensor_msgs/msg/Imu` | Base -> EKF | Reliable | ~40 Hz | — |
| `/joint_states` | `sensor_msgs/msg/JointState` | Base -> RSP | Reliable | ~25 Hz | — |
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR -> Nav2/SLAM | Best Effort | 5–10 Hz | — |
| `/cmd_vel_nav` | `geometry_msgs/msg/Twist` | Nav2 -> Smoother | Reliable | 10 Hz | — |
| `/cmd_vel_smoothed` | `geometry_msgs/msg/Twist` | Smoother -> CollisionMon | Reliable | 15 Hz | — |
| `/cmd_vel_safe` | `geometry_msgs/msg/Twist` | CollisionMon -> Base | Reliable | 15 Hz | — |
| `/karv2/supervisor/status` | `karv2_interfaces/msg/SupervisorStatus` | Base -> Mission/Tools | Reliable | 20 Hz | — |
| `/karv2/mission/status` | `karv2_interfaces/msg/MissionStatus` | Mission -> Tools | Reliable | 10 Hz | — |

`SupervisorStatus.physical_inhibit` mirrors the MCU's physical inhibit
feedback: `UNKNOWN=0`, `ASSERTED_STOP=1`, and `RELEASED_RUN=2`. Live
autonomous arming and the motion gate require `RELEASED_RUN`; the MCU enable
command or a missing/unknown feedback signal is never treated as proof that
the independent cutoff path is safe. Simulation explicitly has no actuator and
uses a synthetic safe value only inside the simulation supervisor path.

### Serial Bandwidth Budget Analysis (Measured CDR Sizes)

Assuming ~32 bytes XRCE-DDS + HDLC framing overhead per message:
- **115200 baud (11,520 B/s raw)**: 50/50/5/20 Hz requires 16,780 B/s (**145%**, exceeds link). At 115200 baud, rates MUST be throttled (`<= 15/20/2/15 Hz`).
- **460800 baud (46,080 B/s raw, configured default)**:
  - Default `25 Hz WheelState + 40 Hz ImuRaw + 4 Hz McuStatus + 20 Hz WheelCommand`: ~10,864 B/s (**23.6%** utilization).
  - Full `50 Hz WheelState + 50 Hz ImuRaw + 5 Hz McuStatus + 20 Hz WheelCommand`: 16,780 B/s (**36.4%** utilization, well under 75% budget).

## 2. Services

| Service | Type | Purpose |
|---|---|---|
| `/karv2/mcu/arm` | `karv2_interfaces/srv/McuArm` | Exclusive arm with mode (`IDLE`, `BENCH_DUTY`, `AUTONOMY_RPM`), owner ID, session ID, `expected_config_rev`, and bounded limits. |
| `/karv2/mcu/stop` | `karv2_interfaces/srv/McuStop` | Immediate zero + optional `latch_stop` or `clear_latch_and_fault`. |
| `/karv2/mcu/config` | `karv2_interfaces/srv/McuConfig` | Read, RAM stage, NVS dual-slot CRC commit, or reset defaults (refused if armed/moving or rev mismatch). |
| `/karv2/mcu/wheel_test` | `karv2_interfaces/srv/McuWheelTest` | Firmware-owned finite duration `[50, 5000] ms` wheel test (wheel bitmask FL=1, FR=2, RL=4, RR=8) with cancel. |
| `/karv2/supervisor/arm` | `karv2_interfaces/srv/SupervisorArm` | Operator/Mission arm/disarm/stop/clear authority through single base supervisor. |
| `/karv2/supervisor/stop` | `std_srvs/srv/Trigger` | Supervisor + MCU stop latch. |
| `/karv2/mission/command` | `karv2_interfaces/srv/MissionCommand` | Explicit mission `PREPARE`, `START`, `ABORT`, `RESET`. |
