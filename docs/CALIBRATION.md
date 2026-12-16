# KarV2 Calibration Procedures

All calibration parameters are stored in `config/robot_profile.yaml` with explicit `units`, `min/max`, `origin` (`provisional` vs `measured`), and `apply_condition`. Always review the staged diff before committing; backups are automatically archived under `config/backups/`.

## 1. Wheel Polarity & Motor Inversion Check (Lifted, Gate G3)

1. Lift all four wheels securely off the ground; confirm physical cutoff switch is accessible.
2. Start bench stack: `./scripts/bringup.sh --mode bench`.
3. Test each wheel individually at low duty for 500 ms:
   ```bash
   ros2 run karv2_tools karv2 motor-test --wheel FL --duty 20 --duration-ms 500 --confirm
   ros2 run karv2_tools karv2 motor-test --wheel FR --duty 20 --duration-ms 500 --confirm
   ros2 run karv2_tools karv2 motor-test --wheel RL --duty 20 --duration-ms 500 --confirm
   ros2 run karv2_tools karv2 motor-test --wheel RR --duty 20 --duration-ms 500 --confirm
   ```
4. Positive duty MUST spin each wheel forward (top of tire moving toward `+X` nose). If reversed, update `wheels.motor_invert` (`0`/`1`) in `config/robot_profile.yaml` and run `karv2 config sync-mcu`.

## 2. Encoder PPR Calibration (Gate G4)

Single-channel encoders are calibrated per wheel in **actual wheel revolutions** (not motor shaft revolutions):
```bash
./scripts/calibrate.sh encoder --wheel ALL --samples 3
```
- Mark a clear tape reference on each wheel.
- Collect at least `2–3` independent samples per wheel (`>= 1` full wheel turn each).
- Compare spread (`< 5%` expected). If geared wheels do not backdrive freely, use supervised finite low-power pulses (`karv2 motor-test`) rather than forcing the gearbox.
- Committing updates both `config/robot_profile.yaml` (`origin: measured`) and ESP32 NVS (`McuConfig OP_COMMIT_NVS`).

## 3. IMU Stationary Bias & Mounting Check

1. Place rover stationary on a flat level surface.
2. Run:
   ```bash
   ./scripts/calibrate.sh imu --duration-s 5.0
   ```
3. Verify gravity vector is `[~0, ~0, +9.81] m/s^2`. Tilt nose UP and verify `accel_m_s2[0] > 0`; rotate CCW viewed from top (`+Z`) and verify `gyro_rad_s[2] > 0`. Update `sensors.imu.rpy_rad` if mounted rotated.

## 4. Wheel Diameter & Effective Skid-Steer Track Width (Gate G5)

1. Measure a straight `2.000 m` (or `3.000 m`) flat test track on the actual floor surface.
2. Run `./scripts/calibrate.sh geometry --measured-distance-m 2.000`, drive/roll straight, and accept the measured `wheel_diameter_m`.
3. Mark heading, rotate in-place `2.0` complete CCW revolutions, run `./scripts/calibrate.sh geometry --turns 2.0`, and accept `effective_track_width_m`.
4. **Restart ROS nodes** (`restart_nav_and_urdf`) after geometry changes so URDF, `karv2_base`, and Nav2 reload identical dimensions.

## 5. Closed-Loop Wheel PI Tuning (Lifted -> Loaded, Gate G4/G5)

1. Run bounded step tests per wheel:
   ```bash
   ./scripts/calibrate.sh pid --wheel FL --target-rpm 40.0 --duration-ms 1500 --confirm
   ```
2. Inspect `steady_state_rpm`, `overshoot_pct`, and `rise_time_s`. Adjust `pid_ff`, `pid_kp`, `pid_ki`, `pid_kd` in `config/robot_profile.yaml` and sync to MCU via `karv2 config sync-mcu`.
