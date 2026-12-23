# MCU -> Host compact IMU acquisition (/karv2/mcu/imu)
# Converted to REP-145 sensor_msgs/Imu (/imu/data_raw) on Pi base node.

uint64 mcu_stamp_us
uint64 boot_id
uint32 sample_seq
uint8 imu_identity
bool valid
int16[3] accel_raw
int16[3] gyro_raw
int16 temp_raw
float32[3] accel_m_s2
float32[3] gyro_rad_s
float32 temperature_c
# Same MCU clock as acquisition. Zero indicates unavailable (simulation).
uint64 publish_stamp_us
