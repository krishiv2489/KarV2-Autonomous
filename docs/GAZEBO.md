# B5 · KarV2 Harmonic laboratory

Use [harmonic.launch.py](../ros_ws/src/karv2_gazebo/launch/harmonic.launch.py) for the headless physics model. The existing lightweight SimMCU remains a separate regression fixture. Never run both in one graph. The Gazebo launch starts no navigation, localization, serial driver, agent, hardware process or manual server. It starts disarmed.

## Reproduce the checks

Use an isolated Jazzy container, without host networking, shared IPC, devices or an agent. From the checkout root on a machine with Docker, start a disposable environment. The following mounts only the repository read-only and performs the build in a temporary copy.

```bash
docker run --rm -it -v "$PWD:/source:ro" ros:jazzy-ros-base bash
```

Inside the container run the following. The installation needs network access. The runtime uses localhost discovery and a private Gazebo partition.

```bash
set -e
mkdir /lab
cd /lab
cp -r /source/{ros_ws,config,scripts} .
cd ros_ws
rm -rf /lab/ros_ws/{build,install,log}
export DEBIAN_FRONTEND=noninteractive LIBGL_ALWAYS_SOFTWARE=1
export ROS_DOMAIN_ID=95 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export GZ_PARTITION=karv2_b5 GZ_IP=127.0.0.1
apt-get update
apt-get install -y --no-install-recommends ros-jazzy-ros-gz-sim ros-jazzy-ros-gz-bridge \
  ros-jazzy-robot-state-publisher ros-jazzy-xacro ros-jazzy-tf2-ros-py \
  ros-jazzy-ament-cmake-pytest python3-colcon-common-extensions python3-pytest \
  libgl1-mesa-dri libegl-mesa0 libglx-mesa0 build-essential
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to karv2_gazebo --parallel-workers 2
source install/setup.bash
python3 -m pytest -v src/karv2_gazebo/test
bash ../scripts/test_harmonic.sh
```

The last command launches the isolated model, exercises the manual supervisor with a simulated command stream, verifies dropout and STOP, and closes the launch. For a stationary inspection, replace the last line with `ros2 launch karv2_gazebo harmonic.launch.py`. The probe never belongs on a rover host. GitHub Actions runs the same check in the Harmonic job.

## Data flow

| Source | Destination | Meaning |
|---|---|---|
| Expanded karv2_description | Gazebo and robot_state_publisher | Identical wheel, chassis, IMU and laser geometry |
| /karv2/gz/joints | /karv2/mcu/wheel_state | Joint angle increments become unsigned counts with fractional carry, in profile order |
| /karv2/gz/imu | /karv2/mcu/imu → /imu/data_raw | Acceleration and angular velocity in imu_link |
| /karv2/gz/lidar | /scan | 360 simulated rays in laser, front wall initially 2 m ahead |
| /karv2/mcu/wheel_command | Four /karv2/gz/*/velocity topics | Logical wheel RPM converted to rad/s in joint order |
| Base supervisor | /joint_states, /wheel/odom and odom → base_footprint | Only encoder odometry feeds the public transform |
| robot_state_publisher | base_footprint and descendants | Static links and wheel rotations |

The adapter reuses the SimMCU arm, stop, configuration and wheel-test service types. Finite wheel tests remain unsupported in simulation. The MCU reports physical inhibit UNKNOWN. The simulator does not emulate electrical feedback. Sensor acquisition uses Gazebo time. Session expiry and dropout checks use steady time so pausing physics cannot renew a lease. Restart the launch after a simulation time reset.

## Verification boundaries

- test_refuse_nonisolated_launch rejects a wrong domain, subnet discovery, explicit peers, visible device paths and an agent executable.
- test_model_plugins_and_missing_joint checks all four controller bindings and both sensor plugins.
- test_unsigned_counts_and_stale_samples checks reordered and incomplete arrays, nonfinite inputs, timestamps, direction changes and fractional carry.
- test_feedback_dropout_and_command_expiry checks stale or missing input and the 300 ms command boundary.
- test_reversal_deadtime_and_single_wheel_stall checks reversal at 79/80 ms and a stopped wheel at 599/600 ms.
- [The live probe](../scripts/check_harmonic.py) checks typed sensor streams, TF connectivity, unique publishers, unsigned counts, odometry, a decreasing wall range, command loss, latched STOP and clean teardown.

This is a velocity-controlled rigid-body simulation. The synthetic PPR, ideal joint drives, duty-to-speed approximation, IMU and laser sampling are test fixtures. They cannot establish wheel polarity, loaded traction, real breakaway, braking distance, physical cutoff or sensor accuracy. No SLAM, Nav2 or physical commissioning is included.
