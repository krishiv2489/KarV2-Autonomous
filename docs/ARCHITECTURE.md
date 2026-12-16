# KarV2-Autonomous System Architecture

## 1. Layered Autonomy Stack

```text
+-------------------------------------------------------------------+
| Competition Operator: `karv2` CLI / Textual TUI / `bringup.sh`    |
+------------------------------+------------------------------------+
                               | Services: /karv2/mission/command
                               |           /karv2/supervisor/arm|stop
                               v
+-------------------------------------------------------------------+
| Raspberry Pi 5 (Ubuntu 24.04 ARM64, ROS 2 Jazzy)                  |
|                                                                   |
|  [karv2_mission_node] --(NavigateToPose)--> [Nav2 Stack]          |
|         |                                        | /cmd_vel_nav   |
|         |                                        v                |
|         |                             [velocity_smoother]         |
|         |                                        | /cmd_vel_smthd |
|         |                                        v                |
|         |                             [collision_monitor]         |
|         |                                        | /cmd_vel_safe  |
|         v                                        v                |
|  [karv2_base_node (Single Safety Supervisor)] <-------------------+
|         |                 ^                 ^                     |
|         | /wheel/odom     | /imu/data_raw   | /scan               |
|         +--------+--------+                 |                     |
|                  v                          |                     |
|           [ekf_filter_node]          [sllidar_node]               |
|                  | odom->base_footprint     | USB 115200          |
|           [amcl / slam_toolbox]             v                     |
|                  | map->odom         [RPLIDAR A1M8]               |
|                  v                                                |
|  [micro_ros_agent serial --dev /dev/karv2_esp32 -b 460800]        |
+------------------------------+------------------------------------+
                               | USB-UART0 (XRCE-DDS framed)
                               v
+-------------------------------------------------------------------+
| ESP32S NodeMCU (ESP-IDF 5.5 + micro_ros_espidf_component Jazzy)   |
|  - uros_task    : XRCE-DDS agent ping/reconnect + ROS pubs/srvs   |
|  - sensor_task  : 100 Hz PCNT x4 + I2C MPU6500/6050               |
|  - motor_task   : 100 Hz sole writer of LEDC 20kHz + GPIO23 EN    |
+-------------------------------------------------------------------+
```

## 2. TF2 Single-Authority Tree (REP-103 / REP-105)

- `map -> odom`: published solely by `slam_toolbox` (`--mode mapping`) OR `nav2_amcl` (`--mode localize` / `mission` / `sim`) — never both simultaneously.
- `odom -> base_footprint`: published solely by `ekf_filter_node` (`robot_localization` 2D EKF, fusing `/wheel/odom` `vx + vyaw` and `/imu/data_raw` `vyaw`).
- `base_footprint -> base_link`: published solely by `robot_state_publisher` (`z = +wheel_radius`).
- `base_link -> {chassis_link, front_left_wheel_link, front_right_wheel_link, rear_left_wheel_link, rear_right_wheel_link, imu_link, laser_mount_link -> laser}`: published solely by `robot_state_publisher` from `config/robot_profile.yaml`.

## 3. Control & Safety Ownership

- **Single motor writer**: ESP32 `motor_task` owns `KV2_ENABLE_GPIO` (GPIO23) and 8 LEDC PWM channels. No other task writes GPIO/LEDC.
- **Single ROS authority**: `karv2_base_node` is the sole node publishing `/karv2/mcu/wheel_command`. Manual bench commands (`/karv2/cmd_vel_manual`) and autonomous Nav2 commands (`/cmd_vel_safe`) pass through the same supervisor gate with mutually exclusive session owners.
- **Simulation isolation**: `--mode sim` substitutes `karv2_sim_mcu_node` for physical `micro_ros_agent` + `sllidar_node`, keeping the entire ROS 2 graph identical without opening any physical serial device.
