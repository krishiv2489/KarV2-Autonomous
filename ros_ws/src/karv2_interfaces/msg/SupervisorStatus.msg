# Pi Base Supervisor status (/karv2/supervisor/status)

uint8 GATE_REASON_OK = 0
uint8 GATE_REASON_DISARMED = 1
uint8 GATE_REASON_MCU_OFFLINE = 2
uint8 GATE_REASON_MCU_NOT_READY = 3
uint8 GATE_REASON_MCU_FAULT = 4
uint8 GATE_REASON_STOP_LATCHED = 5
uint8 GATE_REASON_SCAN_STALE = 6
uint8 GATE_REASON_ODOM_STALE = 7
uint8 GATE_REASON_IMU_STALE = 8
uint8 GATE_REASON_TF_UNAVAILABLE = 9
uint8 GATE_REASON_CMD_TIMEOUT = 10
uint8 GATE_REASON_TILT_EXCEEDED = 11
uint8 GATE_REASON_SLIP_OR_DISAGREEMENT = 12
uint8 GATE_REASON_CALIBRATION_INCOMPLETE = 13
uint8 GATE_REASON_OWNER_MISMATCH = 14
uint8 GATE_REASON_SIM_NO_ACTUATION = 15
uint8 GATE_REASON_PHYSICAL_INHIBIT_UNKNOWN = 16
uint8 GATE_REASON_INVALID_LIMITS = 17

uint64 stamp_ns
bool mcu_connected
bool mcu_ready
bool calibration_valid
bool odom_fresh
bool imu_fresh
bool scan_fresh
bool tf_ready
bool localization_trusted
bool armed
uint8 mcu_state
uint8 owner_id
uint8 gate_reason
uint8 physical_inhibit
uint32 active_session_id
uint32 fault_flags
float32 cmd_vx_mps
float32 cmd_wz_rad_s
float32 actual_vx_mps
float32 actual_wz_rad_s
float32 roll_rad
float32 pitch_rad
