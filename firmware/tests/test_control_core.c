#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "karv2/config_store.h"
#include "karv2/control_core.h"
#include "karv2/pid_controller.h"
#include "karv2/rpm_estimator.h"

static void make_calibrated_cfg(Kv2Config *cfg)
{
    kv2_config_defaults(cfg);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        cfg->encoder_ppr[i] = 200.0f;
    }
    cfg->max_duty_pct = 45;
    cfg->max_rpm = 90.0f;
    cfg->watchdog_ms = 300;
    cfg->reversal_deadtime_ms = 80;
    cfg->stall_timeout_ms = 300;
    cfg->stall_min_delta_counts = 2;
}

static void test_config_crc_and_bounds(void)
{
    Kv2Config cfg;
    kv2_config_defaults(&cfg);
    assert(kv2_config_validate(&cfg));
    assert(!kv2_config_all_ppr_calibrated(&cfg));

    cfg.revision = 2;
    cfg.generation = 5;
    cfg.encoder_ppr[0] = 200.0f;
    cfg.encoder_ppr[1] = 200.0f;
    cfg.encoder_ppr[2] = 200.0f;
    cfg.encoder_ppr[3] = 200.0f;
    assert(kv2_config_all_ppr_calibrated(&cfg));

    Kv2ConfigBlob blob;
    kv2_config_to_blob(&cfg, &blob);

    Kv2Config decoded;
    assert(kv2_config_from_blob(&blob, &decoded));
    assert(decoded.revision == 2 && decoded.generation == 5 && decoded.persisted);
    assert(fabsf(decoded.encoder_ppr[2] - 200.0f) < 1e-6f);

    /* Corrupt CRC -> reject */
    blob.crc32 ^= 0x1234u;
    assert(!kv2_config_from_blob(&blob, &decoded));

    /* Out-of-bounds watchdog (> 350ms) -> reject */
    cfg.watchdog_ms = 351;
    assert(!kv2_config_validate(&cfg));
    cfg.watchdog_ms = 300;
    cfg.reversal_deadtime_ms = 79;
    assert(!kv2_config_validate(&cfg));
    cfg.reversal_deadtime_ms = 80;
    cfg.encoder_ppr[0] = NAN;
    assert(!kv2_config_validate(&cfg));
}

static void test_rpm_estimator_sparse_and_reset(void)
{
    Kv2WheelRpmTracker tr;
    kv2_rpm_tracker_reset(&tr);

    /* Uncalibrated PPR: pulse_hz valid, rpm_valid must stay false (NaN) */
    Kv2RpmOutput out = kv2_rpm_tracker_update(&tr, 100, 1000000ULL, true, 0.0f, 20, false);
    assert(!out.rpm_valid && isnan(out.measured_rpm));
    out = kv2_rpm_tracker_update(&tr, 110, 1050000ULL, true, 0.0f, 20, false);
    assert(fabsf(out.pulse_hz - 200.0f) < 1.0f);
    assert(!out.rpm_valid && isnan(out.measured_rpm));

    /* Calibrated PPR=200, forward 200 pulses/s = 60 RPM */
    kv2_rpm_tracker_reset(&tr);
    (void)kv2_rpm_tracker_update(&tr, 0, 1000000ULL, true, 200.0f, 25, false);
    out = kv2_rpm_tracker_update(&tr, 10, 1050000ULL, true, 200.0f, 25, false);
    assert(out.rpm_valid && out.dir_estimate == KV2_DIR_FORWARD);
    assert(fabsf(out.measured_rpm - 60.0f) < 0.5f);

    /* Duplicate snapshot timestamp (motor_task runs before sensor_task updates) MUST NOT wipe RPM history! */
    out = kv2_rpm_tracker_update(&tr, 10, 1050000ULL, true, 200.0f, 25, false);
    assert(out.rpm_valid && out.dir_estimate == KV2_DIR_FORWARD);
    assert(fabsf(out.measured_rpm - 60.0f) < 0.5f);

    /* Coasting while applied_duty==0 with moving pulses -> DIR_UNKNOWN, rpm_valid=false */
    out = kv2_rpm_tracker_update(&tr, 15, 1060000ULL, true, 200.0f, 0, false);
    assert(out.dir_estimate == KV2_DIR_UNKNOWN && !out.rpm_valid && isnan(out.measured_rpm));

    /* No pulses past timeout -> drops to 0 Hz and 0 RPM when duty==0 */
    out = kv2_rpm_tracker_update(&tr, 15, 1400000ULL, true, 200.0f, 0, false);
    assert(out.dir_estimate == KV2_DIR_ZERO && out.rpm_valid && fabsf(out.measured_rpm) < 1e-4f);

    /* True backwards time jump -> resets cleanly without spike */
    out = kv2_rpm_tracker_update(&tr, 15, 1390000ULL, true, 200.0f, 25, false);
    assert(!out.rpm_valid);

    /* Counter reset -> re-anchors cleanly without spike */
    out = kv2_rpm_tracker_update(&tr, 2, 1410000ULL, true, 200.0f, 25, false);
    assert(!out.rpm_valid);
}

static void test_arm_watchdog_reversal_and_stop(void)
{
    Kv2Config cfg;
    make_calibrated_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);

    Kv2ControlSensorInput sin = {
        .stamp_us = 10000ULL,
        .encoder_count = {0, 0, 0, 0},
        .encoder_valid = {true, true, true, true},
        .physical_inhibit = KV2_INHIBIT_UNKNOWN,
    };
    kv2_control_tick(&core, &sin, 10);
    assert(core.state == KV2_STATE_DISARMED);
    assert(kv2_control_all_zero_applied(&core));

    /* Reject wrong config revision */
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 111, 99, 30, 60.0f, 20) ==
           KV2_ARM_REJECT_CONFIG_REV_MISMATCH);

    /* Reject RPM arm if uncalibrated */
    Kv2Config uncal = cfg;
    uncal.encoder_ppr[3] = 0.0f;
    kv2_control_apply_config(&core, &uncal);
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 111, 1, 30, 60.0f, 20) ==
           KV2_ARM_REJECT_PPR_UNCALIBRATED);
    kv2_control_apply_config(&core, &cfg);

    /* Arm in bench duty mode */
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 111, 1, 30, 60.0f, 20) ==
           KV2_ARM_REJECT_NONE);
    assert(core.state == KV2_STATE_ARMED_IDLE);

    /* Second owner cannot arm while armed */
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 222, 1, 30, 60.0f, 25) ==
           KV2_ARM_REJECT_ALREADY_ARMED);

    int16_t d_fwd[4] = {20, 20, 20, 20};
    float r_zero[4] = {0, 0, 0, 0};
    /* Reject wrong session, seq=0, out-of-range duty, or RPM mode while in duty arm */
    assert(!kv2_control_accept_command(&core, 999, 1, 200, KV2_CMD_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, d_fwd, r_zero, 30));
    assert(!kv2_control_accept_command(&core, 111, 0, 200, KV2_CMD_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, d_fwd, r_zero, 30));
    int16_t d_over[4] = {31, 0, 0, 0};
    assert(!kv2_control_accept_command(&core, 111, 1, 200, KV2_CMD_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, d_over, r_zero, 30));
    assert(!kv2_control_accept_command(&core, 111, 1, 200, KV2_CMD_VELOCITY_RPM, KV2_OWNER_MANUAL_BENCH, d_fwd, r_zero, 30));

    /* Accept valid command and verify slew ramp */
    assert(kv2_control_accept_command(&core, 111, 1, 200, KV2_CMD_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, d_fwd, r_zero, 30));
    for (int step = 0; step < 5; ++step) {
        sin.stamp_us = (uint64_t)(40 + step * 10) * 1000ULL;
        kv2_control_tick(&core, &sin, (uint64_t)(40 + step * 10));
    }
    assert(core.applied_duty_pct[0] == 20);

    /* Reject replayed sequence */
    assert(!kv2_control_accept_command(&core, 111, 1, 200, KV2_CMD_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, d_fwd, r_zero, 85));

    /* Reverse command must enforce >= 80ms zero deadtime */
    int16_t d_rev[4] = {-20, -20, -20, -20};
    assert(kv2_control_accept_command(&core, 111, 2, 250, KV2_CMD_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, d_rev, r_zero, 90));
    sin.stamp_us = 100000ULL;
    kv2_control_tick(&core, &sin, 100);
    assert(kv2_control_all_zero_applied(&core));
    assert(core.reversing_deadtime[0]);
    sin.stamp_us = 179000ULL;
    kv2_control_tick(&core, &sin, 179);
    assert(kv2_control_all_zero_applied(&core));
    sin.stamp_us = 180000ULL;
    kv2_control_tick(&core, &sin, 180);
    assert(core.applied_duty_pct[0] < 0);

    /* Watchdog expiry at lease=250ms (from cmd at t=90 -> t=340) */
    sin.stamp_us = 340000ULL;
    kv2_control_tick(&core, &sin, 340);
    assert(core.state == KV2_STATE_FAULT);
    assert(kv2_control_all_zero_applied(&core));
    assert((core.fault_flags & KV2_FAULT_WATCHDOG) != 0u);
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 112, 1, 30, 60.0f, 341) ==
           KV2_ARM_REJECT_FAULT_ACTIVE);
    assert(kv2_control_clear_latch_and_fault(&core, 341));
    assert(core.state == KV2_STATE_DISARMED);
}

static void test_closed_loop_pid_and_stall_and_inhibit(void)
{
    Kv2Config cfg;
    make_calibrated_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);

    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 500, 1, 45, 90.0f, 100) ==
           KV2_ARM_REJECT_NONE);

    int16_t d_zero[4] = {0, 0, 0, 0};
    float r_tgt[4] = {40.0f, 40.0f, 40.0f, 40.0f};
    assert(kv2_control_accept_command(&core, 500, 1, 300, KV2_CMD_VELOCITY_RPM, KV2_OWNER_AUTONOMY, d_zero, r_tgt, 100));

    /* Feed steady encoder pulses matching ~40 RPM (200 PPR -> 133.33 Hz = 1.333 counts / 10ms) */
    Kv2ControlSensorInput sin = {
        .stamp_us = 100000ULL,
        .encoder_count = {0, 0, 0, 0},
        .encoder_valid = {true, true, true, true},
        .physical_inhibit = KV2_INHIBIT_RELEASED_RUN,
    };
    for (int t = 1; t <= 20; ++t) {
        const uint64_t ms = (uint64_t)(100 + t * 10);
        sin.stamp_us = ms * 1000ULL;
        const int64_t cnt = (int64_t)((t * 4) / 3);
        for (int w = 0; w < 4; ++w) {
            sin.encoder_count[w] = cnt;
        }
        if (t % 10 == 0) {
            assert(kv2_control_accept_command(&core, 500, (uint32_t)(1 + t), 300, KV2_CMD_VELOCITY_RPM, KV2_OWNER_AUTONOMY, d_zero, r_tgt, ms));
        }
        kv2_control_tick(&core, &sin, ms);
    }
    assert(core.state == KV2_STATE_ACTIVE_RPM);
    assert(core.applied_duty_pct[0] > 0);
    assert(core.fault_flags == 0u);

    /* Freeze wheel RR (index 3) while others keep turning -> stall fault after 300ms */
    for (int t = 21; t <= 60; ++t) {
        const uint64_t ms = (uint64_t)(100 + t * 10);
        sin.stamp_us = ms * 1000ULL;
        const int64_t cnt = (int64_t)((t * 4) / 3);
        sin.encoder_count[0] = cnt;
        sin.encoder_count[1] = cnt;
        sin.encoder_count[2] = cnt;
        /* sin.encoder_count[3] stays frozen! */
        if (core.state == KV2_STATE_ACTIVE_RPM && t % 10 == 0) {
            (void)kv2_control_accept_command(&core, 500, (uint32_t)(1 + t), 300, KV2_CMD_VELOCITY_RPM, KV2_OWNER_AUTONOMY, d_zero, r_tgt, ms);
        }
        kv2_control_tick(&core, &sin, ms);
    }
    assert(core.state == KV2_STATE_FAULT);
    assert((core.fault_flags & KV2_FAULT_STALL_RR) != 0u);
    assert(kv2_control_all_zero_applied(&core));

    /* Clear stall fault, test physical inhibit trip & no-restart on reclosure */
    assert(kv2_control_clear_latch_and_fault(&core, 800));
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 501, 1, 45, 90.0f, 810) ==
           KV2_ARM_REJECT_NONE);
    assert(kv2_control_accept_command(&core, 501, 1, 300, KV2_CMD_VELOCITY_RPM, KV2_OWNER_AUTONOMY, d_zero, r_tgt, 810));
    sin.stamp_us = 820000ULL;
    sin.physical_inhibit = KV2_INHIBIT_ASSERTED_STOP;
    kv2_control_tick(&core, &sin, 820);
    assert(core.state == KV2_STATE_FAULT);
    assert((core.fault_flags & KV2_FAULT_INHIBIT_TRIP) != 0u);
    assert(kv2_control_all_zero_applied(&core));

    /* Releasing inhibit switch must NOT auto-restart or auto-arm */
    sin.stamp_us = 830000ULL;
    sin.physical_inhibit = KV2_INHIBIT_RELEASED_RUN;
    kv2_control_tick(&core, &sin, 830);
    assert(core.state == KV2_STATE_FAULT);
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 502, 1, 45, 90.0f, 840) ==
           KV2_ARM_REJECT_FAULT_ACTIVE);
}

static void test_wheel_test_and_agent_loss(void)
{
    Kv2Config cfg;
    make_calibrated_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sin = {
        .stamp_us = 100000ULL,
        .encoder_count = {0, 0, 0, 0},
        .encoder_valid = {true, true, true, true},
        .physical_inhibit = KV2_INHIBIT_UNKNOWN,
    };

    /* Single wheel FL test for 100ms */
    assert(kv2_control_wheel_test(&core, 0x01u, KV2_TEST_MODE_DUTY, 20, 0.0f, 100, false, 100) ==
           KV2_TEST_REJECT_NONE);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    for (int t = 1; t <= 9; ++t) {
        sin.stamp_us = (uint64_t)(100 + t * 10) * 1000ULL;
        kv2_control_tick(&core, &sin, (uint64_t)(100 + t * 10));
    }
    assert(core.applied_duty_pct[0] == 20 && core.applied_duty_pct[1] == 0);
    sin.stamp_us = 200000ULL;
    kv2_control_tick(&core, &sin, 200);
    assert(core.state == KV2_STATE_DISARMED);
    assert(core.wheel_test.last_result == KV2_TEST_RESULT_COMPLETED);
    assert(kv2_control_all_zero_applied(&core));

    /* Agent loss while armed must latch STOP */
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 777, 1, 30, 60.0f, 500) ==
           KV2_ARM_REJECT_NONE);
    kv2_control_on_agent_lost(&core, 520);
    assert(core.state == KV2_STATE_STOP_LATCHED);
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 778, 1, 30, 60.0f, 530) ==
           KV2_ARM_REJECT_STOP_LATCHED);
}

int main(void)
{
    test_config_crc_and_bounds();
    test_rpm_estimator_sparse_and_reset();
    test_arm_watchdog_reversal_and_stop();
    test_closed_loop_pid_and_stall_and_inhibit();
    test_wheel_test_and_agent_loss();
    puts("PASS: all firmware core C control/estimator/PID/NVS-codec/safety tests");
    return 0;
}
