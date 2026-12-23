# B3 · IMU acceptance

Historical handoff reports address 0x68 and register 0x75 reading 0x70. Firmware already supported this case. Address and identity are different. 0x68 identity selects MPU6050-compatible conversion, 0x70 selects MPU6500-compatible conversion. Both use ±2 g and ±250 degrees/s. The latter also sets ACCEL_CONFIG2. Read failure, unsupported identity or failed range readback prevents valid samples. Physical identity, axis mounting and accuracy remain UNKNOWN.

## Timing

The original publisher used elapsed time since the previous poll, reset its phase to that poll, and took a timestamp before executor work. A 25 ms period sampled every 10 ms becomes 30 ms. test_imu_deadlines reproduces 333 old vs 400 new slots in a synthetic 10 s window. The new scheduler advances a fixed deadline and skips missed slots without sending duplicates. This explains a possible mechanism for historical rates near 30 Hz. It does not establish the dominant hardware cause.

Rebuild both endpoints before use. ImuRaw adds publish_stamp_us, taken immediately before rcl_publish. McuStatus adds cumulative per-stream publish errors, missed IMU slots and no-fresh-sample slots. Zero publish time means unavailable. The base reports the following on /diagnostics using up to 200 samples per boot.

- imu_acquisition_hz estimates the sensor loop from acquisition sequence and time. This includes failed reads. Check imu_error_count.
- imu_sample_hz and imu_publish_hz use acquisition and publish timestamps for delivered packets. imu_sample_to_publish_ms is the latest age. Inspect missed slots and error counters separately.
- imu_receive_hz and imu_filtered_hz use host monotonic callback entry and successful filtering times. Check imu_filter_rejections and imu_rx_age_ms for stale data. Jitter is population standard deviation of successive intervals in ms. No cross-clock latency is inferred.

Physical rate and jitter under representative traffic are UNKNOWN. On an independently approved logic-only setup with motor power disconnected and matching endpoints, observe /diagnostics and /karv2/mcu/status over at least 60 s with scan and wheel traffic. Compare windows with the 40 Hz target, reboot boundaries, age and counter changes. Do not infer a USB, I²C or CPU bottleneck from ros2 topic hz alone.

## Gyro calibration

The existing CLI imu calibration path now requires a 1–10 s continuous hardware capture, valid identity, disarmed zero-duty wheels, constant encoder counts, matching boot, finite paired axes, plausible gravity and low motion. Review thresholds of 0.05 rad/s gyro magnitude, ±0.6 m/s² gravity error and 0.15 m/s² per-axis acceleration standard deviation. These are provisional rejection thresholds. Slow constant rotation is indistinguishable from bias using the gyro alone. Physical stationarity and orientation must still be verified independently. The profile stores sensor-frame bias in rad/s. The base subtracts it once before rotation. Simulated data cannot calibrate hardware. No calibration values were changed.

Tests include test_imu_decode_and_identity, test_stationary_bias, test_bad_capture, test_constant_rotation_is_not_bias, test_imu_deadlines and test_stage_rates_and_reboot.
