# MCU -> Host readiness, configuration revision, and fault state (/karv2/mcu/status)

uint8 TEST_RESULT_NONE = 0
uint8 TEST_RESULT_RUNNING = 1
uint8 TEST_RESULT_COMPLETED = 2
uint8 TEST_RESULT_CANCELLED = 3
uint8 TEST_RESULT_FAULTED = 4

uint32 FAULT_PWM_INIT = 1
uint32 FAULT_PWM_WRITE = 2
uint32 FAULT_WATCHDOG = 4
uint32 FAULT_STALL_FL = 8
uint32 FAULT_STALL_FR = 16
uint32 FAULT_STALL_RL = 32
uint32 FAULT_STALL_RR = 64
uint32 FAULT_ENCODER_HW = 128
uint32 FAULT_IMU_HW = 256
uint32 FAULT_INHIBIT_TRIP = 512
uint32 FAULT_CONFIG_INVALID = 1024

uint64 mcu_stamp_us
uint64 boot_id
uint32 config_rev
uint32 config_generation
bool config_persisted
bool ppr_calibrated
bool motor_output_ready
bool encoders_ready
bool imu_ready
uint8 imu_identity
uint8 imu_address
uint8 state
uint8 owner_id
uint32 session_id
uint32 fault_flags
uint32 last_cmd_seq
uint16 last_cmd_age_ms
uint16 watchdog_ms
uint16 reversal_deadtime_ms
int16 max_duty_pct
float32 max_rpm
uint8 physical_inhibit
uint32 encoder_error_count
uint32 imu_error_count
bool wheel_test_active
uint8 wheel_test_mask
uint8 wheel_test_last_result
uint32 uptime_ms
# Cumulative counters within this boot
uint32 imu_publish_errors
uint32 wheel_publish_errors
uint32 status_publish_errors
uint32 imu_missed_slots
uint32 imu_no_sample
