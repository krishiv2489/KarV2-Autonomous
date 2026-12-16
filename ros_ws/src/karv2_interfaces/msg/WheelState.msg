# MCU -> Host wheel/encoder/controller telemetry (/karv2/mcu/wheel_state)
# Wheel order everywhere: [0]=FL, [1]=FR, [2]=RL, [3]=RR

uint8 STATE_DISARMED = 0
uint8 STATE_ARMED_IDLE = 1
uint8 STATE_ACTIVE_DUTY = 2
uint8 STATE_ACTIVE_RPM = 3
uint8 STATE_STOP_LATCHED = 4
uint8 STATE_FAULT = 5
uint8 STATE_WHEEL_TEST = 6

uint8 DIR_UNKNOWN = 0
uint8 DIR_FORWARD = 1
uint8 DIR_REVERSE = 2
uint8 DIR_ZERO = 3

uint8 INHIBIT_UNKNOWN = 0
uint8 INHIBIT_ASSERTED_STOP = 1
uint8 INHIBIT_RELEASED_RUN = 2

uint64 mcu_stamp_us
uint64 boot_id
uint32 sample_seq
uint32 last_cmd_seq
uint32 session_id
uint32 config_rev
uint8 state
uint8 owner_id
uint32 fault_flags
uint8[4] encoder_valid
uint8[4] dir_estimate
uint8[4] rpm_valid
int64[4] encoder_count
float32[4] pulse_hz
float32[4] measured_rpm
float32[4] target_rpm
int16[4] requested_duty_pct
int16[4] applied_duty_pct
uint16 cmd_age_ms
uint8 physical_inhibit
