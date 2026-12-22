# KarV2 Autonomous

A four-wheel skid-steer rover built on ROS 2, being developed toward autonomous navigation.

## Status
| Feature | State |
|---|---|
| Four-wheel drive and encoders | Bench tested |
| Closed-loop wheel speed (12 RPM) | Bench tested |
| Web manual control | Built, not validated on the ground |
| SLAM, Nav2, sign detection | Planned |

## Hardware
Raspberry Pi 5, ESP32-WROOM-32, 4x BTS7960, 4x geared motors with encoders,
RPLIDAR A1M8, MPU-family IMU

## Layout
- `firmware/` ESP32 motor control and tests
- `ros_ws/` ROS 2 packages
- `scripts/` build, flash and run helpers
- `docs/` hardware and safety notes

## Safety
Do not drive until a physical E-stop with feedback is verified.

## Background
Started for Robofest Gujarat 6.0 (IGVC). Team: <add names and roles>
