#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "karv2/config_store.h"
#include "karv2/hw_pins.h"
#include "karv2/pid_controller.h"
#include "karv2/rpm_estimator.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    KV2_STATE_DISARMED = 0,
    KV2_STATE_ARMED_IDLE = 1,
    KV2_STATE_ACTIVE_DUTY = 2,
    KV2_STATE_ACTIVE_RPM = 3,
    KV2_STATE_STOP_LATCHED = 4,
    KV2_STATE_FAULT = 5,
    KV2_STATE_WHEEL_TEST = 6,
} Kv2ControlState;

typedef enum {
    KV2_CMD_DISARM_NEUTRAL = 0,
    KV2_CMD_BENCH_DUTY = 1,
    KV2_CMD_VELOCITY_RPM = 2,
    KV2_CMD_STOP_LATCH = 3,
} Kv2CommandMode;

typedef enum {
    KV2_OWNER_NONE = 0,
    KV2_OWNER_AUTONOMY = 1,
    KV2_OWNER_MANUAL_BENCH = 2,
    KV2_OWNER_CALIBRATION = 3,
} Kv2OwnerId;

typedef enum {
    KV2_ARM_IDLE = 1,
    KV2_ARM_BENCH_DUTY = 2,
    KV2_ARM_AUTONOMY_RPM = 3,
} Kv2ArmMode;

typedef enum {
    KV2_ARM_REJECT_NONE = 0,
    KV2_ARM_REJECT_ALREADY_ARMED = 1,
    KV2_ARM_REJECT_FAULT_ACTIVE = 2,
    KV2_ARM_REJECT_STOP_LATCHED = 3,
    KV2_ARM_REJECT_NOT_STATIONARY = 4,
    KV2_ARM_REJECT_CONFIG_REV_MISMATCH = 5,
    KV2_ARM_REJECT_PPR_UNCALIBRATED = 6,
    KV2_ARM_REJECT_INVALID_LIMITS = 7,
    KV2_ARM_REJECT_MOTOR_HW_NOT_READY = 8,
    KV2_ARM_REJECT_WHEEL_TEST_ACTIVE = 9,
} Kv2ArmReject;

typedef enum {
    KV2_TEST_MODE_DUTY = 1,
    KV2_TEST_MODE_RPM = 2,
} Kv2WheelTestMode;

typedef enum {
    KV2_TEST_RESULT_NONE = 0,
    KV2_TEST_RESULT_RUNNING = 1,
    KV2_TEST_RESULT_COMPLETED = 2,
    KV2_TEST_RESULT_CANCELLED = 3,
    KV2_TEST_RESULT_FAULTED = 4,
} Kv2WheelTestResult;

typedef enum {
    KV2_TEST_REJECT_NONE = 0,
    KV2_TEST_REJECT_NOT_DISARMED = 1,
    KV2_TEST_REJECT_FAULT_ACTIVE = 2,
    KV2_TEST_REJECT_STOP_LATCHED = 3,
    KV2_TEST_REJECT_INVALID_ARGS = 4,
    KV2_TEST_REJECT_ALREADY_ACTIVE = 5,
    KV2_TEST_REJECT_PPR_UNCALIBRATED = 6,
    KV2_TEST_REJECT_MOTOR_HW_NOT_READY = 7,
} Kv2WheelTestReject;

typedef enum {
    KV2_INHIBIT_UNKNOWN = 0,
    KV2_INHIBIT_ASSERTED_STOP = 1,
    KV2_INHIBIT_RELEASED_RUN = 2,
} Kv2InhibitState;

enum {
    KV2_FAULT_PWM_INIT = (1u << 0),
    KV2_FAULT_PWM_WRITE = (1u << 1),
    KV2_FAULT_WATCHDOG = (1u << 2),
    KV2_FAULT_STALL_FL = (1u << 3),
    KV2_FAULT_STALL_FR = (1u << 4),
    KV2_FAULT_STALL_RL = (1u << 5),
    KV2_FAULT_STALL_RR = (1u << 6),
    KV2_FAULT_ENCODER_HW = (1u << 7),
    KV2_FAULT_IMU_HW = (1u << 8),
    KV2_FAULT_INHIBIT_TRIP = (1u << 9),
    KV2_FAULT_CONFIG_INVALID = (1u << 10),
};

typedef enum {
    KV2_STALL_PHASE_IDLE = 0,
    KV2_STALL_PHASE_STARTUP = 1,
    KV2_STALL_PHASE_TRACKING = 2,
    KV2_STALL_PHASE_LOST_MOTION = 3,
} Kv2StallPhase;

typedef struct {
    bool active;
    uint8_t wheel_mask;
    uint8_t mode;
    int16_t duty_pct;
    float target_rpm;
    uint32_t session_id;
    uint32_t keepalive_seq;
    uint64_t deadline_ms;
    uint64_t cooldown_until_ms;
    uint8_t last_result;
} Kv2WheelTestState;

typedef struct {
    uint64_t stamp_us;
    int64_t encoder_count[KV2_WHEEL_COUNT];
    bool encoder_valid[KV2_WHEEL_COUNT];
    uint8_t physical_inhibit;
    /* Compile-time hardware configuration, not a claim that the input is
     * currently released.  UNKNOWN remains truthful when this is false. */
    bool physical_inhibit_configured;
} Kv2ControlSensorInput;

typedef struct {
    Kv2ControlState state;
    Kv2ArmMode armed_mode;
    uint8_t owner_id;
    uint32_t session_id;
    uint32_t last_seq;
    uint64_t last_cmd_ms;
    uint64_t last_encoder_stamp_us;
    uint16_t effective_lease_ms;
    int16_t session_max_duty_pct;
    float session_max_rpm;

    bool motor_output_ready;
    uint32_t fault_flags;

    Kv2Config config;

    int16_t requested_duty_pct[KV2_WHEEL_COUNT];
    float target_rpm[KV2_WHEEL_COUNT];
    int16_t applied_duty_pct[KV2_WHEEL_COUNT];

    int8_t last_nonzero_sign[KV2_WHEEL_COUNT];
    uint64_t zero_since_ms[KV2_WHEEL_COUNT];
    bool reversing_deadtime[KV2_WHEEL_COUNT];

    bool stall_monitoring[KV2_WHEEL_COUNT];
    uint32_t startup_window_ms[KV2_WHEEL_COUNT];
    bool stall_startup[KV2_WHEEL_COUNT];
    uint64_t stall_anchor_ms[KV2_WHEEL_COUNT];
    int64_t stall_anchor_count[KV2_WHEEL_COUNT];
    /* Test-visible bounded stall diagnostics.  These are retained after a
     * stall fault so the fault snapshot is not erased by motor zeroing. */
    uint8_t stall_phase[KV2_WHEEL_COUNT];
    uint64_t stall_last_progress_ms[KV2_WHEEL_COUNT];
    int64_t stall_last_progress_count[KV2_WHEEL_COUNT];
    uint32_t stall_no_progress_ms[KV2_WHEEL_COUNT];
    bool rpm_tracking_error[KV2_WHEEL_COUNT];
    uint64_t rpm_error_since_ms[KV2_WHEEL_COUNT];
    uint32_t rpm_tracking_error_ms[KV2_WHEEL_COUNT];
    bool stall_fault_snapshot_valid[KV2_WHEEL_COUNT];
    int16_t stall_fault_applied_duty_pct[KV2_WHEEL_COUNT];
    Kv2RpmOutput stall_fault_rpm_outputs[KV2_WHEEL_COUNT];

    Kv2WheelRpmTracker rpm_trackers[KV2_WHEEL_COUNT];
    Kv2RpmOutput rpm_outputs[KV2_WHEEL_COUNT];
    Kv2WheelPidState pids[KV2_WHEEL_COUNT];

    Kv2WheelTestState wheel_test;
} Kv2ControlCore;

uint32_t kv2_startup_stall_window_ms(const Kv2ControlCore *core, int wheel);
void kv2_control_init(Kv2ControlCore *core, const Kv2Config *initial_cfg, bool motor_output_ready);
void kv2_control_set_motor_ready(Kv2ControlCore *core, bool ready);
void kv2_control_latch_fault(Kv2ControlCore *core, uint32_t fault_bit, uint64_t now_ms);

Kv2ArmReject kv2_control_arm(
    Kv2ControlCore *core,
    uint8_t arm_mode,
    uint8_t owner_id,
    uint32_t session_id,
    uint32_t expected_config_rev,
    int16_t max_duty_pct,
    float max_rpm,
    uint64_t now_ms
);

void kv2_control_stop(Kv2ControlCore *core, bool latch_stop, uint64_t now_ms);
bool kv2_control_clear_latch_and_fault(Kv2ControlCore *core, uint64_t now_ms);
void kv2_control_on_agent_lost(Kv2ControlCore *core, uint64_t now_ms);

bool kv2_control_accept_command(
    Kv2ControlCore *core,
    uint32_t session_id,
    uint32_t seq,
    uint16_t lease_ms,
    uint8_t mode,
    uint8_t owner_id,
    const int16_t duty_pct[KV2_WHEEL_COUNT],
    const float target_rpm[KV2_WHEEL_COUNT],
    uint64_t now_ms
);

bool kv2_control_test_keepalive(Kv2ControlCore *core, uint32_t session_id,
                                uint32_t seq, uint64_t now_ms);

Kv2WheelTestReject kv2_control_wheel_test(
    Kv2ControlCore *core,
    uint8_t wheel_mask,
    uint8_t mode,
    int16_t duty_pct,
    float target_rpm,
    uint16_t duration_ms,
    uint32_t session_id,
    bool cancel,
    uint64_t now_ms
);

bool kv2_control_can_update_config(const Kv2ControlCore *core);
void kv2_control_apply_config(Kv2ControlCore *core, const Kv2Config *new_cfg);

void kv2_control_tick(Kv2ControlCore *core, const Kv2ControlSensorInput *sensor_in, uint64_t now_ms);
bool kv2_control_all_zero_applied(const Kv2ControlCore *core);

#ifdef __cplusplus
}
#endif
