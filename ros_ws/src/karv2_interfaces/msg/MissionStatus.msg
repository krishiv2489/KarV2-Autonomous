# Competition Mission Manager state (/karv2/mission/status)

uint8 STATE_BOOT = 0
uint8 STATE_SELF_CHECK = 1
uint8 STATE_WAIT_FOR_ARM = 2
uint8 STATE_READY = 3
uint8 STATE_NAV_STOP = 4
uint8 STATE_DWELL_1 = 5
uint8 STATE_AVOID_BOX = 6
uint8 STATE_TERRAIN = 7
uint8 STATE_TURN = 8
uint8 STATE_STOP_ACTION = 9
uint8 STATE_DWELL_2 = 10
uint8 STATE_PARK = 11
uint8 STATE_DONE = 12
uint8 STATE_ABORT_FAULT = 13

uint8 ABORT_NONE = 0
uint8 ABORT_OPERATOR = 1
uint8 ABORT_SELF_CHECK_FAILED = 2
uint8 ABORT_PROFILE_DISABLED = 3
uint8 ABORT_POSE_UNTRUSTED = 4
uint8 ABORT_NAV_FAILED = 5
uint8 ABORT_SUPERVISOR_GATE = 6
uint8 ABORT_TIMEOUT = 7
uint8 ABORT_STOP_SIGN_MISSING = 8

uint64 stamp_ns
uint8 state
uint8 abort_reason
uint8 step_index
uint8 total_steps
bool mission_profile_approved
bool ready_to_start
bool armed
bool pose_trusted
float32 pose_x_m
float32 pose_y_m
float32 pose_yaw_rad
float32 pose_cov_xy
float32 dwell_remaining_s
float32 elapsed_s
