# Host -> MCU wheel command (/karv2/mcu/wheel_command)
# Wheel order everywhere: [0]=FL, [1]=FR, [2]=RL, [3]=RR

uint8 MODE_DISARM_NEUTRAL = 0
uint8 MODE_BENCH_DUTY = 1
uint8 MODE_VELOCITY_RPM = 2
uint8 MODE_STOP_LATCH = 3

uint8 OWNER_NONE = 0
uint8 OWNER_AUTONOMY = 1
uint8 OWNER_MANUAL_BENCH = 2
uint8 OWNER_CALIBRATION = 3

uint64 host_stamp_ns
uint32 session_id
uint32 seq
uint16 lease_ms
uint8 mode
uint8 owner_id
int16[4] duty_pct
float32[4] target_rpm
