#include "karv2/control_core.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static int8_t sign_i16(int16_t v)
{
    if (v > 0) {
        return 1;
    }
    if (v < 0) {
        return -1;
    }
    return 0;
}

static int8_t sign_f32(float v)
{
    if (v > 1e-3f) {
        return 1;
    }
    if (v < -1e-3f) {
        return -1;
    }
    return 0;
}

static int16_t rpm_startup_duty_pct(int wheel)
{
    switch (wheel) {
    case KV2_WHEEL_FL:
        return KV2_RPM_STARTUP_DUTY_FL_PCT;
    case KV2_WHEEL_FR:
        return KV2_RPM_STARTUP_DUTY_FR_PCT;
    case KV2_WHEEL_RL:
        return KV2_RPM_STARTUP_DUTY_RL_PCT;
    case KV2_WHEEL_RR:
        return KV2_RPM_STARTUP_DUTY_RR_PCT;
    default:
        return KV2_STALL_DUTY_THRESHOLD_PCT;
    }
}

static float rpm_effective_ff(const Kv2ControlCore *core, int wheel, float target_rpm, int16_t duty_cap)
{
    const float configured_ff = core->config.pid_ff[wheel];
    const float target_abs = fabsf(target_rpm);
    if (!isfinite(target_abs) || target_abs < 1.0f || duty_cap <= 0) {
        return configured_ff;
    }

    const int16_t startup_floor = rpm_startup_duty_pct(wheel) < duty_cap
                                      ? rpm_startup_duty_pct(wheel)
                                      : duty_cap;
    if (startup_floor <= 0) {
        return configured_ff;
    }

    /* The measured breakaway duty is a baseline, not a permanent clamp that
     * the PI term must spend several seconds overcoming.  Make the baseline
     * part of feed-forward at low target RPM, while retaining the configured
     * feed-forward value for the normal operating range. */
    const float floor_ff = (float)startup_floor / target_abs;
    return floor_ff > configured_ff ? floor_ff : configured_ff;
}

static uint32_t elapsed_ms_saturated(uint64_t now_ms, uint64_t since_ms)
{
    if (now_ms <= since_ms) {
        return 0u;
    }
    const uint64_t elapsed = now_ms - since_ms;
    return elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
}

static uint32_t rpm_startup_stall_window_ms(const Kv2ControlCore *core, int wheel)
{
    uint32_t window_ms = core->config.stall_timeout_ms;
    const float target_rpm = fabsf(core->target_rpm[wheel]);
    const float ppr = core->config.encoder_ppr[wheel];
    if (target_rpm < 1.0f || !isfinite(target_rpm) || ppr < 1.0f || !isfinite(ppr)) {
        return window_ms;
    }

    /* A single encoder count is real progress at this resolution.  The
     * startup allowance is therefore for the first expected pulse, not for
     * two quantized counts.  The configured timeout remains authoritative
     * when it is already longer, and the hard 5 s bound remains in force. */
    const float expected_pulse_ms = 60000.0f / (target_rpm * ppr);
    const float pulse_budget_ms =
        expected_pulse_ms +
        (float)KV2_RPM_STALL_STARTUP_GRACE_MS +
        (float)KV2_RPM_STALL_DEADLINE_MARGIN_MS;
    if (!isfinite(pulse_budget_ms) || pulse_budget_ms <= (float)window_ms) {
        return window_ms;
    }

    uint64_t bounded_ms = (uint64_t)ceilf(pulse_budget_ms);
    if (bounded_ms > KV2_HARD_MAX_STALL_TIMEOUT_MS) {
        bounded_ms = KV2_HARD_MAX_STALL_TIMEOUT_MS;
    }
    if (bounded_ms > window_ms) {
        window_ms = (uint32_t)bounded_ms;
    }
    return window_ms;
}

static void update_rpm_tracking_diagnostic(Kv2ControlCore *core, int wheel, uint64_t now_ms, bool rpm_mode)
{
    if (!rpm_mode || !isfinite(core->target_rpm[wheel]) ||
        fabsf(core->target_rpm[wheel]) < 1.0f || !core->rpm_outputs[wheel].rpm_valid ||
        !isfinite(core->rpm_outputs[wheel].measured_rpm)) {
        return;
    }

    const float target_abs = fabsf(core->target_rpm[wheel]);
    const float error = fabsf(core->target_rpm[wheel] - core->rpm_outputs[wheel].measured_rpm);
    const float tolerance = fmaxf(1.0f, target_abs * 0.20f);
    if (error > tolerance) {
        if (!core->rpm_tracking_error[wheel]) {
            core->rpm_tracking_error[wheel] = true;
            core->rpm_error_since_ms[wheel] = now_ms;
        }
        core->rpm_tracking_error_ms[wheel] = elapsed_ms_saturated(now_ms, core->rpm_error_since_ms[wheel]);
    } else {
        core->rpm_tracking_error[wheel] = false;
        core->rpm_error_since_ms[wheel] = 0u;
        core->rpm_tracking_error_ms[wheel] = 0u;
    }
}

static void capture_stall_fault(Kv2ControlCore *core, int wheel, uint64_t now_ms)
{
    core->stall_phase[wheel] = KV2_STALL_PHASE_LOST_MOTION;
    core->stall_fault_snapshot_valid[wheel] = true;
    core->stall_fault_applied_duty_pct[wheel] = core->applied_duty_pct[wheel];
    core->stall_fault_rpm_outputs[wheel] = core->rpm_outputs[wheel];
    core->stall_no_progress_ms[wheel] = elapsed_ms_saturated(now_ms, core->stall_last_progress_ms[wheel]);
}

static uint64_t rpm_zero_timeout_us(const Kv2ControlCore *core, int wheel, bool rpm_mode)
{
    if (!rpm_mode) {
        return KV2_RPM_ZERO_TIMEOUT_US;
    }

    const float target_rpm = fabsf(core->target_rpm[wheel]);
    const float ppr = core->config.encoder_ppr[wheel];
    if (target_rpm < 1.0f || !isfinite(target_rpm) || ppr < 1.0f || !isfinite(ppr)) {
        return KV2_RPM_ZERO_TIMEOUT_US;
    }

    /* Do not discard the sparse pulse history before the next legitimate
     * pulse can arrive.  The same 100 ms bounded margin used by stall timing
     * covers startup phase and sensor-task scheduling. */
    const float expected_pulse_us = 60000000.0f / (target_rpm * ppr);
    const float timeout_us = expected_pulse_us +
                             (float)KV2_RPM_STALL_STARTUP_GRACE_MS * 1000.0f;
    if (!isfinite(timeout_us) || timeout_us <= (float)KV2_RPM_ZERO_TIMEOUT_US) {
        return KV2_RPM_ZERO_TIMEOUT_US;
    }

    uint64_t bounded_us = (uint64_t)ceilf(timeout_us);
    const uint64_t hard_max_us = (uint64_t)KV2_HARD_MAX_STALL_TIMEOUT_MS * 1000ULL;
    if (bounded_us > hard_max_us) {
        bounded_us = hard_max_us;
    }
    return bounded_us;
}

static int16_t rpm_stall_threshold_pct(int wheel, int16_t duty_cap)
{
    const int16_t cap = duty_cap > 0 ? duty_cap : 0;
    int16_t threshold = KV2_STALL_DUTY_THRESHOLD_PCT;
    const int16_t startup_floor = rpm_startup_duty_pct(wheel);

    /* If the active cap is below the measured floor, monitor at the cap so a
     * deliberately constrained command remains protected.  Otherwise begin
     * the no-pulse clock at the wheel's measured breakaway duty instead of
     * timing from an ineffective 15% output. */
    if (cap < threshold) {
        threshold = cap;
    }
    if (startup_floor <= cap && startup_floor > threshold) {
        threshold = startup_floor;
    }
    return threshold > 0 ? threshold : 1;
}

bool kv2_control_all_zero_applied(const Kv2ControlCore *core)
{
    if (core == NULL) {
        return true;
    }
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (core->applied_duty_pct[i] != 0) {
            return false;
        }
    }
    return true;
}

static bool all_zero_duty(const int16_t vals[KV2_WHEEL_COUNT])
{
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (vals[i] != 0) {
            return false;
        }
    }
    return true;
}

static bool all_zero_rpm(const float vals[KV2_WHEEL_COUNT])
{
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (fabsf(vals[i]) >= 1e-3f) {
            return false;
        }
    }
    return true;
}

static void zero_targets_and_pids(Kv2ControlCore *core)
{
    memset(core->requested_duty_pct, 0, sizeof(core->requested_duty_pct));
    memset(core->target_rpm, 0, sizeof(core->target_rpm));
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        kv2_pid_reset(&core->pids[i]);
        core->stall_monitoring[i] = false;
        core->stall_startup[i] = false;
    }
}

static void force_zero_applied(Kv2ControlCore *core, uint64_t now_ms)
{
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (core->applied_duty_pct[i] != 0) {
            core->zero_since_ms[i] = now_ms;
        }
        core->applied_duty_pct[i] = 0;
        core->reversing_deadtime[i] = false;
    }
}

void kv2_control_init(Kv2ControlCore *core, const Kv2Config *initial_cfg, bool motor_output_ready)
{
    if (core == NULL) {
        return;
    }
    memset(core, 0, sizeof(*core));
    if (initial_cfg != NULL && kv2_config_validate(initial_cfg)) {
        core->config = *initial_cfg;
    } else {
        kv2_config_defaults(&core->config);
        if (initial_cfg != NULL) {
            core->fault_flags |= KV2_FAULT_CONFIG_INVALID;
        }
    }
    core->motor_output_ready = motor_output_ready;
    if (!motor_output_ready) {
        core->fault_flags |= KV2_FAULT_PWM_INIT;
        core->state = KV2_STATE_FAULT;
    } else {
        core->state = KV2_STATE_DISARMED;
    }
}

void kv2_control_set_motor_ready(Kv2ControlCore *core, bool ready)
{
    if (core == NULL) {
        return;
    }
    core->motor_output_ready = ready;
    if (!ready) {
        kv2_control_latch_fault(core, KV2_FAULT_PWM_WRITE, 0u);
    }
}

void kv2_control_latch_fault(Kv2ControlCore *core, uint32_t fault_bit, uint64_t now_ms)
{
    if (core == NULL) {
        return;
    }
    core->fault_flags |= fault_bit;
    core->state = KV2_STATE_FAULT;
    core->session_id = 0u;
    core->last_seq = 0u;
    core->owner_id = KV2_OWNER_NONE;
    if (core->wheel_test.active) {
        core->wheel_test.active = false;
        core->wheel_test.last_result = KV2_TEST_RESULT_FAULTED;
        core->wheel_test.cooldown_until_ms = now_ms + 200u;
    }
    zero_targets_and_pids(core);
    force_zero_applied(core, now_ms);
}

void kv2_control_stop(Kv2ControlCore *core, bool latch_stop, uint64_t now_ms)
{
    if (core == NULL) {
        return;
    }
    core->session_id = 0u;
    core->last_seq = 0u;
    core->owner_id = KV2_OWNER_NONE;
    if (core->wheel_test.active) {
        core->wheel_test.active = false;
        core->wheel_test.last_result = KV2_TEST_RESULT_CANCELLED;
        core->wheel_test.cooldown_until_ms = now_ms + 200u;
    }
    zero_targets_and_pids(core);
    force_zero_applied(core, now_ms);
    if (core->fault_flags != 0u || core->state == KV2_STATE_FAULT) {
        core->state = KV2_STATE_FAULT;
    } else if (latch_stop) {
        core->state = KV2_STATE_STOP_LATCHED;
    } else {
        core->state = KV2_STATE_DISARMED;
    }
}

bool kv2_control_clear_latch_and_fault(Kv2ControlCore *core, uint64_t now_ms)
{
    (void)now_ms;
    if (core == NULL || !kv2_control_all_zero_applied(core)) {
        return false;
    }
    if (!core->motor_output_ready) {
        return false;
    }
    /* Non-recoverable hardware init/write failures stay latched until reboot. */
    if ((core->fault_flags & (KV2_FAULT_PWM_INIT | KV2_FAULT_PWM_WRITE)) != 0u) {
        return false;
    }
    core->fault_flags &= ~(KV2_FAULT_WATCHDOG | KV2_FAULT_STALL_FL | KV2_FAULT_STALL_FR |
                           KV2_FAULT_STALL_RL | KV2_FAULT_STALL_RR | KV2_FAULT_INHIBIT_TRIP |
                           KV2_FAULT_CONFIG_INVALID);
    if (core->state == KV2_STATE_STOP_LATCHED || core->state == KV2_STATE_FAULT) {
        core->state = KV2_STATE_DISARMED;
    }
    return true;
}

void kv2_control_on_agent_lost(Kv2ControlCore *core, uint64_t now_ms)
{
    if (core == NULL) {
        return;
    }
    const bool was_active = (core->state == KV2_STATE_ARMED_IDLE ||
                             core->state == KV2_STATE_ACTIVE_DUTY ||
                             core->state == KV2_STATE_ACTIVE_RPM ||
                             core->state == KV2_STATE_WHEEL_TEST);
    kv2_control_stop(core, was_active, now_ms);
}

Kv2ArmReject kv2_control_arm(
    Kv2ControlCore *core,
    uint8_t arm_mode,
    uint8_t owner_id,
    uint32_t session_id,
    uint32_t expected_config_rev,
    int16_t max_duty_pct,
    float max_rpm,
    uint64_t now_ms
)
{
    if (core == NULL) {
        return KV2_ARM_REJECT_MOTOR_HW_NOT_READY;
    }
    if (!core->motor_output_ready) {
        return KV2_ARM_REJECT_MOTOR_HW_NOT_READY;
    }
    if (core->state == KV2_STATE_FAULT || core->fault_flags != 0u) {
        return KV2_ARM_REJECT_FAULT_ACTIVE;
    }
    if (core->state == KV2_STATE_STOP_LATCHED) {
        return KV2_ARM_REJECT_STOP_LATCHED;
    }
    if (core->wheel_test.active || core->state == KV2_STATE_WHEEL_TEST) {
        return KV2_ARM_REJECT_WHEEL_TEST_ACTIVE;
    }
    if (core->state != KV2_STATE_DISARMED) {
        return KV2_ARM_REJECT_ALREADY_ARMED;
    }
    if (!kv2_control_all_zero_applied(core) || now_ms < core->wheel_test.cooldown_until_ms) {
        return KV2_ARM_REJECT_NOT_STATIONARY;
    }
    if (expected_config_rev != core->config.revision) {
        return KV2_ARM_REJECT_CONFIG_REV_MISMATCH;
    }
    if (session_id == 0u || owner_id == KV2_OWNER_NONE || owner_id > KV2_OWNER_CALIBRATION) {
        return KV2_ARM_REJECT_INVALID_LIMITS;
    }
    if (arm_mode != KV2_ARM_IDLE && arm_mode != KV2_ARM_BENCH_DUTY &&
        arm_mode != KV2_ARM_AUTONOMY_RPM) {
        return KV2_ARM_REJECT_INVALID_LIMITS;
    }
    if (arm_mode == KV2_ARM_AUTONOMY_RPM && !kv2_config_all_ppr_calibrated(&core->config)) {
        return KV2_ARM_REJECT_PPR_UNCALIBRATED;
    }
    const int16_t eff_duty = (max_duty_pct > 0 && max_duty_pct <= core->config.max_duty_pct)
                                 ? max_duty_pct
                                 : core->config.max_duty_pct;
    const float eff_rpm = (isfinite(max_rpm) && max_rpm >= 1.0f && max_rpm <= core->config.max_rpm)
                              ? max_rpm
                              : core->config.max_rpm;
    if (eff_duty < 1 || eff_duty > KV2_HARD_MAX_DUTY_PCT || !isfinite(eff_rpm) || eff_rpm <= 0.0f) {
        return KV2_ARM_REJECT_INVALID_LIMITS;
    }

    zero_targets_and_pids(core);
    core->armed_mode = (Kv2ArmMode)arm_mode;
    core->owner_id = owner_id;
    core->session_id = session_id;
    core->last_seq = 0u;
    core->last_cmd_ms = now_ms;
    core->effective_lease_ms = core->config.watchdog_ms;
    core->session_max_duty_pct = eff_duty;
    core->session_max_rpm = eff_rpm;
    core->state = KV2_STATE_ARMED_IDLE;
    return KV2_ARM_REJECT_NONE;
}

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
)
{
    if (core == NULL || duty_pct == NULL || target_rpm == NULL) {
        return false;
    }
    if (mode == KV2_CMD_STOP_LATCH) {
        /* STOP wins immediately regardless of session/seq when a valid stop request arrives. */
        kv2_control_stop(core, true, now_ms);
        return true;
    }
    if (core->state == KV2_STATE_FAULT || core->state == KV2_STATE_STOP_LATCHED ||
        core->state == KV2_STATE_DISARMED || core->state == KV2_STATE_WHEEL_TEST) {
        return false;
    }
    if (session_id == 0u || session_id != core->session_id || owner_id != core->owner_id) {
        return false;
    }
    if (seq == 0u || seq <= core->last_seq) {
        return false;
    }

    if (mode == KV2_CMD_DISARM_NEUTRAL) {
        kv2_control_stop(core, false, now_ms);
        return true;
    }

    if (mode == KV2_CMD_BENCH_DUTY) {
        if (core->armed_mode != KV2_ARM_BENCH_DUTY) {
            return false;
        }
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            if (duty_pct[i] < -core->session_max_duty_pct ||
                duty_pct[i] > core->session_max_duty_pct) {
                return false;
            }
        }
        core->last_seq = seq;
        core->last_cmd_ms = now_ms;
        uint16_t clamped_lease = lease_ms;
        if (clamped_lease < KV2_HARD_MIN_WATCHDOG_MS) {
            clamped_lease = core->config.watchdog_ms;
        }
        if (clamped_lease > core->config.watchdog_ms) {
            clamped_lease = core->config.watchdog_ms;
        }
        core->effective_lease_ms = clamped_lease;
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            core->requested_duty_pct[i] = duty_pct[i];
            core->target_rpm[i] = 0.0f;
        }
        core->state = all_zero_duty(duty_pct) ? KV2_STATE_ARMED_IDLE : KV2_STATE_ACTIVE_DUTY;
        return true;
    }

    if (mode == KV2_CMD_VELOCITY_RPM) {
        if (core->armed_mode != KV2_ARM_AUTONOMY_RPM ||
            !kv2_config_all_ppr_calibrated(&core->config)) {
            return false;
        }
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            if (!isfinite(target_rpm[i]) || fabsf(target_rpm[i]) > core->session_max_rpm) {
                return false;
            }
        }
        core->last_seq = seq;
        core->last_cmd_ms = now_ms;
        uint16_t clamped_lease = lease_ms;
        if (clamped_lease < KV2_HARD_MIN_WATCHDOG_MS) {
            clamped_lease = core->config.watchdog_ms;
        }
        if (clamped_lease > core->config.watchdog_ms) {
            clamped_lease = core->config.watchdog_ms;
        }
        core->effective_lease_ms = clamped_lease;
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            core->target_rpm[i] = target_rpm[i];
            core->requested_duty_pct[i] = 0;
        }
        core->state = all_zero_rpm(target_rpm) ? KV2_STATE_ARMED_IDLE : KV2_STATE_ACTIVE_RPM;
        return true;
    }

    return false;
}

Kv2WheelTestReject kv2_control_wheel_test(
    Kv2ControlCore *core,
    uint8_t wheel_mask,
    uint8_t mode,
    int16_t duty_pct,
    float target_rpm,
    uint16_t duration_ms,
    bool cancel,
    uint64_t now_ms
)
{
    if (core == NULL) {
        return KV2_TEST_REJECT_MOTOR_HW_NOT_READY;
    }
    if (cancel) {
        if (core->wheel_test.active) {
            core->wheel_test.active = false;
            core->wheel_test.last_result = KV2_TEST_RESULT_CANCELLED;
            core->wheel_test.cooldown_until_ms = now_ms + 200u;
            zero_targets_and_pids(core);
            force_zero_applied(core, now_ms);
            if (core->state == KV2_STATE_WHEEL_TEST) {
                core->state = KV2_STATE_DISARMED;
            }
        }
        return KV2_TEST_REJECT_NONE;
    }
    if (!core->motor_output_ready) {
        return KV2_TEST_REJECT_MOTOR_HW_NOT_READY;
    }
    if (core->state == KV2_STATE_FAULT || core->fault_flags != 0u) {
        return KV2_TEST_REJECT_FAULT_ACTIVE;
    }
    if (core->state == KV2_STATE_STOP_LATCHED) {
        return KV2_TEST_REJECT_STOP_LATCHED;
    }
    if (core->wheel_test.active || core->state == KV2_STATE_WHEEL_TEST) {
        return KV2_TEST_REJECT_ALREADY_ACTIVE;
    }
    if (core->state != KV2_STATE_DISARMED || !kv2_control_all_zero_applied(core) ||
        now_ms < core->wheel_test.cooldown_until_ms) {
        return KV2_TEST_REJECT_NOT_DISARMED;
    }
    if (wheel_mask == 0u || (wheel_mask & 0xF0u) != 0u) {
        return KV2_TEST_REJECT_INVALID_ARGS;
    }
    if (duration_ms < KV2_HARD_MIN_TEST_DURATION_MS ||
        duration_ms > KV2_HARD_MAX_TEST_DURATION_MS) {
        return KV2_TEST_REJECT_INVALID_ARGS;
    }
    if (mode == KV2_TEST_MODE_DUTY) {
        if (duty_pct < -KV2_HARD_MAX_BENCH_TEST_DUTY_PCT ||
            duty_pct > KV2_HARD_MAX_BENCH_TEST_DUTY_PCT) {
            return KV2_TEST_REJECT_INVALID_ARGS;
        }
    } else if (mode == KV2_TEST_MODE_RPM) {
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            if ((wheel_mask & (1u << i)) != 0u && core->config.encoder_ppr[i] < 1.0f) {
                return KV2_TEST_REJECT_PPR_UNCALIBRATED;
            }
        }
        if (!isfinite(target_rpm) || fabsf(target_rpm) < 1.0f ||
            fabsf(target_rpm) > core->config.max_rpm) {
            return KV2_TEST_REJECT_INVALID_ARGS;
        }
    } else {
        return KV2_TEST_REJECT_INVALID_ARGS;
    }

    zero_targets_and_pids(core);
    core->wheel_test.active = true;
    core->wheel_test.wheel_mask = wheel_mask;
    core->wheel_test.mode = mode;
    core->wheel_test.duty_pct = duty_pct;
    core->wheel_test.target_rpm = target_rpm;
    core->wheel_test.deadline_ms = now_ms + duration_ms;
    core->wheel_test.last_result = KV2_TEST_RESULT_RUNNING;
    core->state = KV2_STATE_WHEEL_TEST;
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if ((wheel_mask & (1u << i)) != 0u) {
            if (mode == KV2_TEST_MODE_DUTY) {
                core->requested_duty_pct[i] = duty_pct;
            } else {
                core->target_rpm[i] = target_rpm;
            }
        }
    }
    return KV2_TEST_REJECT_NONE;
}

bool kv2_control_can_update_config(const Kv2ControlCore *core)
{
    if (core == NULL) {
        return false;
    }
    if (core->wheel_test.active) {
        return false;
    }
    if (core->state != KV2_STATE_DISARMED && core->state != KV2_STATE_STOP_LATCHED &&
        core->state != KV2_STATE_FAULT) {
        return false;
    }
    return kv2_control_all_zero_applied(core);
}

void kv2_control_apply_config(Kv2ControlCore *core, const Kv2Config *new_cfg)
{
    if (core == NULL || new_cfg == NULL || !kv2_config_validate(new_cfg)) {
        return;
    }
    core->config = *new_cfg;
    zero_targets_and_pids(core);
}

static int16_t slew_limit_duty(int16_t prev, int16_t target)
{
    /* Immediate zero drop on stop/coast; slew limit only when energizing or ramping. */
    if (target == 0) {
        return 0;
    }
    const int delta = (int)target - (int)prev;
    if (abs(delta) <= KV2_HARD_DUTY_SLEW_PCT_PER_TICK) {
        return target;
    }
    return (int16_t)(prev + (delta > 0 ? KV2_HARD_DUTY_SLEW_PCT_PER_TICK : -KV2_HARD_DUTY_SLEW_PCT_PER_TICK));
}

void kv2_control_tick(Kv2ControlCore *core, const Kv2ControlSensorInput *sensor_in, uint64_t now_ms)
{
    if (core == NULL || sensor_in == NULL) {
        return;
    }

    /* 1. Hardware inhibit check always wins once command authority exists.
     * A disabled GPIO4 feedback input truthfully reports UNKNOWN.  That
     * explicit, finite wheel-test path is allowed to run only under the
     * operator's independent physical motor-power cutoff.  UNKNOWN remains
     * fail-closed for normal manual/autonomous authority and for a configured
     * feedback input (including a configured-input read failure). */
    const bool command_authority = (core->state == KV2_STATE_ARMED_IDLE ||
                                    core->state == KV2_STATE_ACTIVE_DUTY ||
                                    core->state == KV2_STATE_ACTIVE_RPM ||
                                    core->state == KV2_STATE_WHEEL_TEST);
    const bool allow_unconfigured_bench_unknown =
        core->state == KV2_STATE_WHEEL_TEST &&
        !sensor_in->physical_inhibit_configured &&
        sensor_in->physical_inhibit == KV2_INHIBIT_UNKNOWN;
    const bool configured_feedback_released =
        sensor_in->physical_inhibit_configured &&
        sensor_in->physical_inhibit == KV2_INHIBIT_RELEASED_RUN;
    if (command_authority && !allow_unconfigured_bench_unknown &&
        !configured_feedback_released) {
        kv2_control_latch_fault(core, KV2_FAULT_INHIBIT_TRIP, now_ms);
    }

    /* 2. Check active wheel test deadline or active command lease watchdog. */
    if (core->state == KV2_STATE_WHEEL_TEST) {
        if (!core->wheel_test.active || now_ms >= core->wheel_test.deadline_ms) {
            core->wheel_test.active = false;
            core->wheel_test.last_result = KV2_TEST_RESULT_COMPLETED;
            core->wheel_test.cooldown_until_ms = now_ms + 200u;
            zero_targets_and_pids(core);
            force_zero_applied(core, now_ms);
            core->state = KV2_STATE_DISARMED;
        }
    } else if (core->state == KV2_STATE_ARMED_IDLE ||
               core->state == KV2_STATE_ACTIVE_DUTY ||
               core->state == KV2_STATE_ACTIVE_RPM) {
        const uint16_t lease = (core->effective_lease_ms > 0u &&
                                core->effective_lease_ms <= core->config.watchdog_ms)
                                   ? core->effective_lease_ms
                                   : core->config.watchdog_ms;
        if (now_ms >= core->last_cmd_ms && (now_ms - core->last_cmd_ms) >= lease) {
            /* Watchdog expired: revoke authority, zero motors immediately, record flag. */
            core->fault_flags |= KV2_FAULT_WATCHDOG;
            kv2_control_stop(core, false, now_ms);
        }
    }

    /* 3. Update sparse-pulse RPM estimators using PREVIOUS tick's applied duty polarity. */
    const bool rpm_mode_for_estimator = (core->state == KV2_STATE_ACTIVE_RPM) ||
                                        (core->state == KV2_STATE_WHEEL_TEST &&
                                         core->wheel_test.mode == KV2_TEST_MODE_RPM);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        core->rpm_outputs[i] = kv2_rpm_tracker_update_with_timeout(
            &core->rpm_trackers[i],
            sensor_in->encoder_count[i],
            sensor_in->stamp_us,
            sensor_in->encoder_valid[i],
            core->config.encoder_ppr[i],
            core->applied_duty_pct[i],
            core->reversing_deadtime[i],
            rpm_zero_timeout_us(core, i, rpm_mode_for_estimator)
        );
        update_rpm_tracking_diagnostic(core, i, now_ms, rpm_mode_for_estimator);
    }

    /* 4. If disarmed / stop-latched / fault / hardware not ready -> immediate zero. */
    if (!core->motor_output_ready ||
        core->state == KV2_STATE_DISARMED ||
        core->state == KV2_STATE_STOP_LATCHED ||
        core->state == KV2_STATE_FAULT) {
        zero_targets_and_pids(core);
        force_zero_applied(core, now_ms);
        return;
    }

    const bool rpm_mode = (core->state == KV2_STATE_ACTIVE_RPM) ||
                          (core->state == KV2_STATE_WHEEL_TEST &&
                           core->wheel_test.mode == KV2_TEST_MODE_RPM);
    const bool bench_duty_test = (core->state == KV2_STATE_WHEEL_TEST &&
                                  core->wheel_test.mode == KV2_TEST_MODE_DUTY);
    const int16_t duty_cap = bench_duty_test
                                 ? KV2_HARD_MAX_BENCH_TEST_DUTY_PCT
                                 : ((core->state == KV2_STATE_WHEEL_TEST)
                                        ? core->config.max_duty_pct
                                        : core->session_max_duty_pct);

    /* 5. Stall detection for closed-loop RPM mode (or high sustained bench duty). */
    const bool check_stall = (core->state == KV2_STATE_ACTIVE_RPM) ||
                             (core->state == KV2_STATE_WHEEL_TEST &&
                              core->wheel_test.mode == KV2_TEST_MODE_RPM);
    if (check_stall) {
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            const int16_t applied = core->applied_duty_pct[i];
            const int16_t stall_threshold = rpm_stall_threshold_pct(i, duty_cap);
            if (abs(applied) >= stall_threshold && sensor_in->encoder_valid[i]) {
                if (!core->stall_monitoring[i]) {
                    core->stall_monitoring[i] = true;
                    core->stall_startup[i] = true;
                    core->stall_phase[i] = KV2_STALL_PHASE_STARTUP;
                    core->stall_anchor_ms[i] = now_ms;
                    core->stall_anchor_count[i] = sensor_in->encoder_count[i];
                    core->stall_last_progress_ms[i] = now_ms;
                    core->stall_last_progress_count[i] = sensor_in->encoder_count[i];
                    core->stall_no_progress_ms[i] = 0u;
                    core->rpm_tracking_error[i] = false;
                    core->rpm_error_since_ms[i] = 0u;
                    core->rpm_tracking_error_ms[i] = 0u;
                    core->stall_fault_snapshot_valid[i] = false;
                } else {
                    const int64_t count = sensor_in->encoder_count[i];
                    /* Any positive encoder progress refreshes the motion-loss
                     * clock. Requiring two low-PPR counts in one timeout
                     * window confuses a slow motor with a stopped motor. */
                    if (count > core->stall_last_progress_count[i]) {
                        core->stall_last_progress_ms[i] = now_ms;
                        core->stall_last_progress_count[i] = count;
                        core->stall_anchor_ms[i] = now_ms;
                        core->stall_anchor_count[i] = count;
                        core->stall_no_progress_ms[i] = 0u;
                        core->stall_startup[i] = false;
                        core->stall_phase[i] = KV2_STALL_PHASE_TRACKING;
                    } else {
                        core->stall_no_progress_ms[i] =
                            elapsed_ms_saturated(now_ms, core->stall_last_progress_ms[i]);
                        const uint32_t stall_window_ms = core->stall_startup[i]
                                                             ? rpm_startup_stall_window_ms(core, i)
                                                             : core->config.stall_timeout_ms;
                        core->stall_phase[i] = core->stall_startup[i]
                                                   ? KV2_STALL_PHASE_STARTUP
                                                   : KV2_STALL_PHASE_TRACKING;
                        if (core->stall_no_progress_ms[i] >= stall_window_ms) {
                            capture_stall_fault(core, i, now_ms);
                            kv2_control_latch_fault(core, (KV2_FAULT_STALL_FL << i), now_ms);
                            return;
                        }
                    }
                }
            } else {
                core->stall_monitoring[i] = false;
                core->stall_startup[i] = false;
            }
        }
    } else {
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            core->stall_monitoring[i] = false;
            core->stall_startup[i] = false;
        }
    }

    /* 6. Compute desired per-wheel duty and enforce reversal deadtime + slew limit. */
    const float dt_s = (float)KV2_CONTROL_PERIOD_MS / 1000.0f;

    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        int16_t desired = 0;
        if (rpm_mode) {
            const float tgt = core->target_rpm[i];
            const int8_t desired_sign = sign_f32(tgt);
            if (desired_sign == 0) {
                kv2_pid_reset(&core->pids[i]);
                desired = 0;
            } else if (core->last_nonzero_sign[i] != 0 &&
                       desired_sign != core->last_nonzero_sign[i] &&
                       (core->applied_duty_pct[i] != 0 ||
                        (now_ms - core->zero_since_ms[i]) < core->config.reversal_deadtime_ms)) {
                /* Wait in zero/coast deadtime before energizing reverse direction. */
                kv2_pid_reset(&core->pids[i]);
                core->reversing_deadtime[i] = true;
                desired = 0;
            } else {
                core->reversing_deadtime[i] = false;
                const Kv2PidParams p = {
                    .kp = core->config.pid_kp[i],
                    .ki = core->config.pid_ki[i],
                    .kd = core->config.pid_kd[i],
                    .ff = rpm_effective_ff(core, i, tgt, duty_cap),
                    .max_duty_pct = duty_cap,
                };
                desired = kv2_pid_step(
                    &core->pids[i],
                    &p,
                    tgt,
                    core->rpm_outputs[i].measured_rpm,
                    core->rpm_outputs[i].rpm_valid,
                    dt_s
                );
                const int16_t effective_startup_floor =
                    rpm_startup_duty_pct(i) < duty_cap ? rpm_startup_duty_pct(i) : duty_cap;
                /* The breakaway floor is only a startup/invalid-measurement
                 * aid.  Once a reciprocal-period RPM estimate is valid, the
                 * PI output may move below that floor; otherwise a valid
                 * overspeed could never converge downward. */
                const bool need_startup_floor =
                    core->stall_startup[i] || !core->rpm_outputs[i].rpm_valid ||
                    !isfinite(core->rpm_outputs[i].measured_rpm);
                if (need_startup_floor && effective_startup_floor > 0 &&
                    abs(desired) < effective_startup_floor) {
                    desired = (int16_t)(desired_sign * effective_startup_floor);
                }
            }
        } else {
            desired = core->requested_duty_pct[i];
            if (desired > duty_cap) {
                desired = duty_cap;
            } else if (desired < -duty_cap) {
                desired = -duty_cap;
            }
            const int8_t desired_sign = sign_i16(desired);
            if (desired_sign != 0 && core->last_nonzero_sign[i] != 0 &&
                desired_sign != core->last_nonzero_sign[i] &&
                (core->applied_duty_pct[i] != 0 ||
                 (now_ms - core->zero_since_ms[i]) < core->config.reversal_deadtime_ms)) {
                core->reversing_deadtime[i] = true;
                desired = 0;
            } else {
                core->reversing_deadtime[i] = false;
            }
        }

        /* A finite, explicitly-authorized bench duty test is a direct PWM
         * diagnostic.  Keep reversal deadtime above, then apply the requested
         * signed duty without the normal operating-profile slew/cap path.
         * All normal and RPM-controlled paths retain the existing slew limit. */
        const int16_t next_applied = bench_duty_test
                                         ? desired
                                         : slew_limit_duty(core->applied_duty_pct[i], desired);
        if (core->applied_duty_pct[i] != 0 && next_applied == 0) {
            core->zero_since_ms[i] = now_ms;
        }
        core->applied_duty_pct[i] = next_applied;
        if (next_applied != 0) {
            core->last_nonzero_sign[i] = sign_i16(next_applied);
        }
    }
}
