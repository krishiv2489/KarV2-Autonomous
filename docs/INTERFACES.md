# KarV2 interfaces · ROS 2 Jazzy

This revision includes [S1](DECISIONS.md). B2 remains pending. [Handoff](HANDOFF.md) records historical measurements. A nominal rate is a schedule, never evidence of current hardware performance.

## Transport and ownership

The canonical [messages](../ros_ws/src/karv2_interfaces/msg) and [services](../ros_ws/src/karv2_interfaces/srv) are shared with ESP-IDF via the firmware symlink. Rebuild both sides after changing definitions. MCU transport is micro-ROS XRCE-DDS over UART0, default 460800 baud, through the Pi agent. No serial-line commissioning protocol is active in this build.

The [launch file](../ros_ws/src/karv2_bringup/launch/karv2_bringup.launch.py) selects live or simulated publishers. Do not share a ROS domain between them. The simulator substitutes for MCU endpoints. It uses a 40 Hz physics step for wheel and IMU output, 4 Hz status and optional 8 Hz scan. Its feedback and timing establish no physical safety state.

## Topics

Root namespace shown. Types use package/msg/Name. R means reliable, BE means best effort. For external drivers, distinguish subscription compatibility from offered QoS. All rates are nominal Hz unless indicated. Services and events have no periodic guarantee.

| Name | Type | Publisher → subscriber | Delivery and cadence |
|---|---|---|---|
| `/karv2/mcu/wheel_command` | karv2_interfaces/msg/WheelCommand | karv2_base → karv2_mcu | R, active session on 20 Hz tick plus transition messages |
| `/karv2/mcu/wheel_state` | karv2_interfaces/msg/WheelState | MCU → base, tools | BE, 25 (40 ms) |
| `/karv2/mcu/imu` | karv2_interfaces/msg/ImuRaw | MCU → base, tools | BE, 40 target, phase-aligned 25 ms deadlines and fresh sequence required, see [timing](IMU.md) |
| `/karv2/mcu/status` | karv2_interfaces/msg/McuStatus | MCU → base, tools | R, 4 (250 ms) |
| `/karv2/supervisor/status` | karv2_interfaces/msg/SupervisorStatus | base → tools, mission | R, 20 default control tick |
| `/diagnostics` | diagnostic_msgs/msg/DiagnosticArray | base → diagnostics consumers | R, 1 |
| `/imu/data_raw` | sensor_msgs/msg/Imu | base → EKF | R, per usable stamped sample |
| `/wheel/odom` | nav_msgs/msg/Odometry | base → EKF | R, per available wheel estimate |
| `/joint_states` | sensor_msgs/msg/JointState | base → robot_state_publisher | R, same estimate as wheel odometry |
| `/odometry/filtered` | nav_msgs/msg/Odometry | EKF → base, mission | 30 target, reliable subscribers |
| `/scan` | sensor_msgs/msg/LaserScan | LiDAR or simulator → base, tools, navigation | Sensor-data subscribers, live target 10 |
| `/karv2/cmd_vel_manual` | geometry_msgs/msg/Twist | tools → base | R, manual input events, browser repeats at 120 ms while held |
| `/cmd_vel_nav` | geometry_msgs/msg/Twist | controller or behavior → velocity smoother | 10 configured controller/behavior cycles |
| `/cmd_vel_smoothed` | geometry_msgs/msg/Twist | smoother → collision monitor | 15 configured smoothing cycles |
| `/cmd_vel_safe` | geometry_msgs/msg/Twist | collision monitor → base | R subscriber, conditional output, no fixed rate |
| `/amcl_pose` | geometry_msgs/msg/PoseWithCovarianceStamped | AMCL → mission | On localization updates |
| `/karv2/mission/status` | karv2_interfaces/msg/MissionStatus | mission → tools | R, 10 Hz tick |
| `/speed_limit` | nav2_msgs/msg/SpeedLimit | mission → navigation | R, when a speed-limit action occurs, absolute m/s |
| `/camera/image_raw` | sensor_msgs/msg/Image | external publisher → optional detector | Configurable input, reliable subscription, rate UNKNOWN |
| `/karv2/perception/stop_sign_confirmed` | std_msgs/msg/Bool | detector → mission | R, image callback driven |
| `/tf`, `/tf_static` | tf2_msgs/msg/TFMessage | transform owners → TF listeners | Dynamic updates and transient-local fixed transforms respectively |

Hardware scheduling is in [sdkconfig.defaults](../firmware/sdkconfig.defaults) and [main.c](../firmware/main/main.c). The sensor and control tasks each target 10 ms. The executor, UART traffic and sequence checks affect observed publication intervals. Host diagnostic targets in [robot_profile.yaml](../config/robot_profile.yaml) do not reprogram the firmware. [Base callbacks](../ros_ws/src/karv2_base/karv2_base/base_supervisor_node.py) can reject samples. Measure before and after filtering separately.

### Optional ranges

[Range contract and electrical review](RANGES.md). Disabled by default.
All four topics use best-effort delivery. Rate targets assume healthy devices.
RangeSample carries boot_id, mcu_stamp_us, sensor and distance_mm. Zero mm
means invalid. ROS Range uses metres, radians and NaN for invalid results.

| Topic | Type | ID and frame | Target |
| --- | --- | --- | --- |
| /karv2/mcu/range | karv2_interfaces/msg/RangeSample | multiplexed MCU → karv2_ranges | up to ~25.4 Hz nominal combined |
| /karv2/range/sonar_a | sensor_msgs/msg/Range | 0, sonar_a_link | ~7.7 Hz, 0.02–4 m |
| /karv2/range/sonar_b | sensor_msgs/msg/Range | 1, sonar_b_link | ~7.7 Hz, 0.02–4 m |
| /karv2/range/tof | sensor_msgs/msg/Range | 2, tof_link | 10 Hz, 0.03–2 m |

Nominal beam widths are 15° for ultrasound and 25° for infrared.
Include the optional raw stream in any enabled serial budget.

### Serial budget

At 8N1, 460800 baud corresponds to 46,080 wire bytes/s per direction before framing. Recompute serialized sizes from the built messages using [the serialization test](../ros_ws/src/karv2_tools/test/test_calibration_and_cli.py) and [budget helper](../ros_ws/src/karv2_tools/karv2_tools/calibration_math.py). The default telemetry terms are 25 × WheelState, 40 × ImuRaw and 4 × McuStatus per second. The opposite direction carries up to the nominal 20 × WheelCommand plus transitions. Include framing, retries, services and traffic bursts when validating. Serialized message length alone cannot establish utilization or a safe rate. No new wire capture was made.

## Services and action

| Endpoint | Type | Meaning |
|---|---|---|
| `/karv2/mcu/arm` | karv2_interfaces/srv/McuArm | Base requests mode, owner, session, revision and limits |
| `/karv2/mcu/stop` | karv2_interfaces/srv/McuStop | MCU stop, latch or clear handling |
| `/karv2/mcu/config` | karv2_interfaces/srv/McuConfig | Read, stage RAM, commit NVS or reset defaults. Inspect acceptance, rejection reason, revision, generation and persistence. |
| `/karv2/mcu/wheel_test` | karv2_interfaces/srv/McuWheelTest | Finite duty or RPM start (50–5000 ms), renewal or cancellation. See motion authority below. |
| `/karv2/supervisor/arm` | karv2_interfaces/srv/SupervisorArm | Manual or autonomy authority, disarm, stop latch or clear |
| `/karv2/supervisor/stop` | std_srvs/srv/Trigger | Supervisor stop request |
| `/karv2/mission/command` | karv2_interfaces/srv/MissionCommand | Prepare, start, abort or reset |
| `/lifecycle_manager_navigation/is_active` | std_srvs/srv/Trigger | Mission checks navigation lifecycle readiness |
| `/navigate_to_pose` | nav2_msgs/action/NavigateToPose | Mission action client. Relative name resolves here in the root namespace. |

A successful transport call is distinct from request acceptance and completion. For a finite test, correlate the response request ID, fresh samples from the same boot, wheel mask, active flag and terminal result. McuStatus has no terminal request ID. An old COMPLETED value alone is insufficient.

## Frames, units and identity

- ROS axes are +X forward, +Y left and +Z up. Positive yaw is counterclockwise viewed from above. Twist uses linear.x in m/s and angular.z in rad/s. Position is in metres, angles in radians and quaternion components dimensionless.
- Mapping or localization owns `map → odom` according to launch mode. EKF owns `odom → base_footprint` when enabled. Standard bringup disables the base TF broadcaster. Bench mode does not guarantee this transform. Wheel odometry names odom as parent and base_footprint as child.
- [Robot description](../ros_ws/src/karv2_description/urdf/karv2.urdf.xacro) fixes base_footprint → base_link, base_link → imu_link and base_link → laser_mount_link → laser. Scan ranges are metres and angles radians. IMU acceleration is m/s², angular velocity rad/s and temperature °C. Preserve raw sensor counts separately. Raw IMU orientation is unavailable.
- Canonical order is FL, FR, RL, RR. Mask bits are 1, 2, 4, 8. Joint names are front_left_wheel_joint, front_right_wheel_joint, rear_left_wheel_joint and rear_right_wheel_joint. Joint position and velocity are rad and rad/s. Motor targets and observations use wheel RPM. Signed duty is percent. PPR means pulses per wheel revolution. Pulse frequency is Hz.
- Check encoder_valid, rpm_valid and dir_estimate per wheel. Single-channel pulses cannot establish coasting direction. UNKNOWN is distinct from zero. Motor polarity is applied at the hardware boundary.
- MCU timestamps are microseconds within a boot. Use boot_id and per-stream sample_seq to detect resets and duplicates. Wheel and IMU sequences advance at acquisition, so publication gaps do not directly count dropped packets. Base maps accepted timestamps into ROS header time. WheelCommand.host_stamp_ns and supervisor and mission stamp_ns use host monotonic nanoseconds. Do not subtract them from ROS wall time. Leases, command ages, watchdog, reversal delay and stall timeout are milliseconds. Profile freshness windows are seconds.
- Config revision, persisted generation, calibration validity, session ID, sequence and fault flags have distinct meanings. A YAML metadata revision does not prove MCU equality. Reconcile readback before accepting calibration.

## Motion authority

Manual HTTP uses the [existing tools server](../ros_ws/src/karv2_tools/karv2_tools/manual_web.py). GET /api/status reads state. POST routes under /api cover heartbeat, arm, drive, release, stop, clear and bench authorization, start and cancel. The browser polls status every 500 ms and requests a heartbeat every 400 ms during normal operation and every 75 ms during a finite test. Only the owning browser can renew its bench test. Normal manual and autonomy traffic passes through the base. Autonomy consumes collision-monitored velocity.

GPIO23 commands enable. GPIO4 independently reports UNKNOWN=0, ASSERTED_STOP=1 or RELEASED_RUN=2. Every live motion path requires configured RELEASED_RUN. The default build disables feedback and therefore blocks motion. The supervisor mirrors reported feedback. Simulation is not physical evidence.

### Finite test protocol

- A start carries a fresh nonzero uint32 session_id and keepalive_seq zero. A request_id correlates each service response. Acceptance means started, never completed.
- A renewal carries the same session_id and a strictly increasing nonzero keepalive_seq. It changes only the watchdog timestamp and sequence. The MCU ignores motion fields on renewal. A renewal after expiry or at the fixed end time cannot restart the test. Tokens distinguish sessions and provide no authentication.
- CLI and TUI target a 75 ms renewal period. Browser tests require explicit owner heartbeats instead. The client permits one outstanding renewal. Slow service, suspension or a shorter configured watchdog can cause expiry. The MCU uses its own clock and checks deadlines on the 10 ms control tick. The earlier deadline wins, with completion on a tie.
- Cancel wins regardless of session or inhibit. STOP, loss of authority and faults revoke motion. Inspect wheel_test_last_result and fault_flags. The simulator rejects this service, so finite-test coverage comes from native model and offline client tests.

### S1 compatibility

Rebuild firmware, generated micro-ROS types and all Jazzy clients together. McuWheelTest adds keepalive_seq. McuConfig removes the unused pulse-count threshold in both directions. The v1 NVS blob keeps the original two bytes reserved under CRC. Writes zero them and reads ignore them after CRC validation. Old slots outside the tighter bounds are invalid. Boot uses the newest valid slot or RAM defaults if none are valid. No automatic erase or migration. Verify configuration readback before relying on calibration.

## Software verification

[CI](../.github/workflows/ci.yml) runs the native C model, builds the ESP32 application with ESP-IDF 5.5.7, the pinned micro-ROS Jazzy component and shared karv2_interfaces, and tests the Jazzy workspace. No flash, hardware agent, serial hardware or physical motion is involved.

The colcon step uses domain 81. Its aggregate includes the CTest wrappers for karv2_bringup and karv2_description as well as their individual xUnit test cases. Count pytest and xUnit cases once. In PR #1 the 34 cases plus two wrappers produced 36 entries. The explicit manual web rerun is already covered by karv2_tools.

The [drive test](../ros_ws/src/karv2_base/test/test_base_ros_integration.py) named `test_sim_mcu_and_base_supervisor_end_to_end` runs separately on domain 94 with localhost discovery inside the Jazzy container. It creates a simulated MCU, a simulation-mode base supervisor and an observer. It checks invalid Twist rejection, forward odometry and the stop latch. It is outside the colcon count. The simulated request parameters are legacy test inputs, not physical limits or safety acceptance.

### S1 arm limits

Both the supervisor and SimMCU reject out-of-policy arm requests before granting a session. A zero limit requests the current default. The supervisor resolves each default against the tighter profile and MCU readback before forwarding. An explicit negative, non-finite or excessive limit is invalid. The supervisor reports gate reason 17 (INVALID_LIMITS) on local rejection. SimMCU and firmware use McuArm REJECT_INVALID_LIMITS. The simulator reads the same profile as the supervisor. Revision 3 sets 35% and a provisional 12 RPM cap. See [motion limits](MOTION.md). In autonomy, SupervisorStatus.cmd_vx_mps and cmd_wz_rad_s report the resolved command, both zero on rejection. In manual mode the values describe the input to the duty mixer.

Manual HTTP retains ACTION_ARM_BENCH_DUTY and OWNER_MANUAL_BENCH. Its RPM field requests the default, and its drive output remains duty controlled. See the [S1 test matrix and future RPM proposal](SAFETY.md#s1-evidence-for-decisions-24).

## B4 wheel direction contract

The array order is a fixed part of the ROS and NVS formats. [wheels.py](../ros_ws/src/karv2_base/karv2_base/wheels.py) defines it and derives masks and joint names. The profile loader rejects any reordering. The [generator](../scripts/generate_motion_profile.py) exports the validated indices and the profile's motor_invert defaults to C. Pin arrays use designated indices. Run `python3 scripts/generate_motion_profile.py --check` from the repository root after a reviewed profile change.

| Index | Wheel | Mask | RPWM | LPWM | Encoder |
|---:|---|---:|---:|---:|---:|
| 0 | FL | 1 | 25 | 26 | 34 |
| 1 | FR | 2 | 27 | 14 | 35 |
| 2 | RL | 4 | 16 | 17 | 36 |
| 3 | RR | 8 | 18 | 19 | 39 |

Positive duty and RPM mean forward at the wheel. Positive yaw is counterclockwise viewed from above. The bridge helper applies the active inversion bit exactly once after control, at the output driver. A positive electrical result selects RPWM and a negative one selects LPWM. Signs below assume the historical profile. Actual wiring is UNKNOWN until checked separately.

| Motion | Logical FL FR RL RR | Electrical FL FR RL RR |
|---|---|---|
| Forward | + + + + | + − + − |
| Reverse | − − − − | − + − + |
| Left pivot | − + − + | − − − − |
| Right pivot | + − + − | + + + + |

NVS or disarmed calibration can change active inversion. The supervisor checks the MCU configuration against the loaded profile for both manual and autonomous arm. Missing, stale or mismatched direction readback blocks the session with CALIBRATION_INCOMPLETE. An observed MCU reboot invalidates the cached configuration. This check does not establish physical polarity. Finite commissioning uses the MCU's active calibration directly and retains its separate interlocks.

SimMCU exposes inversion as configuration and simulates logical motion. During simulated coast or a sign transition with opposing residual speed, direction is UNKNOWN, rpm_valid is false and signed RPM is NaN. Encoder counts and pulse rate remain unsigned. Hardware direction is estimated from applied logical duty. No software test proves actual motion direction from a single encoder channel.

| Evidence | Test |
|---|---|
| Wire order, joint names and masks | test_wire_layout |
| Reordered profile or nonbinary flags | test_reject_misconfigured_wheels |
| Both drive modes and odometry for all four motion directions | test_logical_motion_and_odometry |
| Logical controller output, estimator signs, electrical signs, invalid flags and hard cap | test_wheel_polarity_once |
| Coasting and reversal uncertainty | test_rpm_estimator_sparse_and_reset and test_simulated_feedback_hides_unobservable_direction |
| Both supervisor arm modes reject a conflicting profile before session allocation | test_sim_mcu_and_base_supervisor_end_to_end |
