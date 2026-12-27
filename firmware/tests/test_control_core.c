#include "karv2/ranging.h"
#include "karv2/imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#include "karv2/config_store.h"
#include "karv2/control_core.h"
#include "karv2/pid_controller.h"
#include "karv2/rpm_estimator.h"
#include "karv2/wheel_output.h"

static void make_calibrated_cfg(Kv2Config *cfg)
{
    kv2_config_defaults(cfg);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        cfg->encoder_ppr[i] = 200.0f;
    }
    cfg->max_duty_pct = 35;
    cfg->max_rpm = KV2_PROFILE_MAX_RPM;
    cfg->watchdog_ms = 300;
    cfg->reversal_deadtime_ms = 80;
    cfg->stall_timeout_ms = 300;
}

static void make_low_speed_cfg(Kv2Config *cfg)
{
    kv2_config_defaults(cfg);
    cfg->revision = 2;
    cfg->encoder_ppr[KV2_WHEEL_FL] = 19.9f;
    cfg->encoder_ppr[KV2_WHEEL_FR] = 20.0f;
    cfg->encoder_ppr[KV2_WHEEL_RL] = 20.3f;
    cfg->encoder_ppr[KV2_WHEEL_RR] = 19.9f;
    cfg->max_duty_pct = 35;
    cfg->max_rpm = KV2_PROFILE_MAX_RPM;
    cfg->watchdog_ms = 300;
    cfg->stall_timeout_ms = 600;
}

static Kv2ControlSensorInput released_input(void)
{
    Kv2ControlSensorInput sensor = {
        .stamp_us = 100000ULL,
        .encoder_count = {0, 0, 0, 0},
        .encoder_valid = {true, true, true, true},
        .physical_inhibit = KV2_INHIBIT_RELEASED_RUN,
        .physical_inhibit_configured = true,
    };
    return sensor;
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

    /* Out-of-bounds watchdog (> 300ms) -> reject */
    cfg.watchdog_ms = 301;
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
    assert(fabsf(out.pulse_hz) < 1e-4f);
    assert(!out.rpm_valid && isnan(out.measured_rpm));
    out = kv2_rpm_tracker_update(&tr, 120, 1100000ULL, true, 0.0f, 20, false);
    assert(fabsf(out.pulse_hz - 200.0f) < 1.0f);
    assert(!out.rpm_valid && isnan(out.measured_rpm));

    /* Calibrated PPR=200, forward 200 pulses/s = 60 RPM.  The first
     * encoder-bearing sample is deliberately not accepted as a speed period. */
    kv2_rpm_tracker_reset(&tr);
    (void)kv2_rpm_tracker_update(&tr, 0, 1000000ULL, true, 200.0f, 25, false);
    out = kv2_rpm_tracker_update(&tr, 10, 1050000ULL, true, 200.0f, 25, false);
    assert(!out.rpm_valid && isnan(out.measured_rpm));
    assert(fabsf(out.pulse_hz) < 1e-4f);
    out = kv2_rpm_tracker_update(&tr, 20, 1100000ULL, true, 200.0f, 25, false);
    assert(out.rpm_valid && out.dir_estimate == KV2_DIR_FORWARD);
    assert(fabsf(out.measured_rpm - 60.0f) < 0.5f);

    /* Duplicate snapshot timestamp (motor_task runs before sensor_task updates) MUST NOT wipe RPM history! */
    out = kv2_rpm_tracker_update(&tr, 20, 1100000ULL, true, 200.0f, 25, false);
    assert(out.rpm_valid && out.dir_estimate == KV2_DIR_FORWARD);
    assert(fabsf(out.measured_rpm - 60.0f) < 0.5f);

    /* Coasting while applied_duty==0 with moving pulses -> DIR_UNKNOWN, rpm_valid=false */
    out = kv2_rpm_tracker_update(&tr, 25, 1110000ULL, true, 200.0f, 0, false);
    assert(out.dir_estimate == KV2_DIR_UNKNOWN && !out.rpm_valid && isnan(out.measured_rpm));

    /* No pulses past timeout -> drops to 0 Hz and 0 RPM when duty==0 */
    out = kv2_rpm_tracker_update(&tr, 25, 1400000ULL, true, 200.0f, 0, false);
    assert(out.dir_estimate == KV2_DIR_ZERO && out.rpm_valid && fabsf(out.measured_rpm) < 1e-4f);

    /* True backwards time jump -> resets cleanly without spike */
    out = kv2_rpm_tracker_update(&tr, 15, 1390000ULL, true, 200.0f, 25, false);
    assert(!out.rpm_valid);

    /* Counter reset -> re-anchors cleanly without spike */
    out = kv2_rpm_tracker_update(&tr, 2, 1410000ULL, true, 200.0f, 25, false);
    assert(!out.rpm_valid);

    /* At 10 RPM and approximately 20 PPR, pulses are about 300ms apart.  The
     * closed-loop timeout must preserve that sparse history, and the RPM
     * anchor must use the immediately preceding pulse rather than the first
     * sample in the tracker. */
    kv2_rpm_tracker_reset(&tr);
    (void)kv2_rpm_tracker_update_with_timeout(
        &tr, 0, 1000000ULL, true, 19.9f, 22, false, 402000ULL);
    out = kv2_rpm_tracker_update_with_timeout(
        &tr, 1, 1300000ULL, true, 19.9f, 22, false, 402000ULL);
    /* This is the live 10 ms first-pulse failure mode: 1 / 10 ms would be
     * about 301.5 RPM, but there is no inter-pulse period yet. */
    assert(!out.rpm_valid && isnan(out.measured_rpm));
    assert(fabsf(out.pulse_hz) < 1e-4f);
    out = kv2_rpm_tracker_update_with_timeout(
        &tr, 2, 1600000ULL, true, 19.9f, 22, false, 402000ULL);
    assert(out.rpm_valid && fabsf(out.measured_rpm - 10.05f) < 0.2f);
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
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 111, 99, 30, 12.0f, 20) ==
           KV2_ARM_REJECT_CONFIG_REV_MISMATCH);

    /* Reject RPM arm if uncalibrated */
    Kv2Config uncal = cfg;
    uncal.encoder_ppr[3] = 0.0f;
    kv2_control_apply_config(&core, &uncal);
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 111, 1, 30, 12.0f, 20) ==
           KV2_ARM_REJECT_PPR_UNCALIBRATED);
    kv2_control_apply_config(&core, &cfg);

    /* Unknown feedback is safe while disarmed; command authority requires
     * an explicitly released independent inhibit input. */
    sin.physical_inhibit = KV2_INHIBIT_RELEASED_RUN;

    /* Arm in bench duty mode */
    sin.physical_inhibit_configured = true;
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 111, 1, 30, 12.0f, 20) ==
           KV2_ARM_REJECT_NONE);
    assert(core.state == KV2_STATE_ARMED_IDLE);

    /* Second owner cannot arm while armed */
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 222, 1, 30, 12.0f, 25) ==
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
    assert(!kv2_control_accept_command(&core, 111, 3, 250, KV2_CMD_BENCH_DUTY,
                                       KV2_OWNER_MANUAL_BENCH, d_rev, r_zero, 340));
    sin.stamp_us = 340000ULL;
    kv2_control_tick(&core, &sin, 340);
    assert(core.state == KV2_STATE_FAULT);
    assert(kv2_control_all_zero_applied(&core));
    assert((core.fault_flags & KV2_FAULT_WATCHDOG) != 0u);
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 112, 1, 30, 12.0f, 341) ==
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

    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 500, 1, 35, 12.0f, 100) ==
           KV2_ARM_REJECT_NONE);

    int16_t d_zero[4] = {0, 0, 0, 0};
    float r_tgt[4] = {12.0f, 12.0f, 12.0f, 12.0f};
    assert(kv2_control_accept_command(&core, 500, 1, 300, KV2_CMD_VELOCITY_RPM, KV2_OWNER_AUTONOMY, d_zero, r_tgt, 100));

    /* Feed steady encoder pulses matching 12 RPM (200 PPR, 40 counts/s) */
    Kv2ControlSensorInput sin = {
        .stamp_us = 100000ULL,
        .encoder_count = {0, 0, 0, 0},
        .encoder_valid = {true, true, true, true},
        .physical_inhibit = KV2_INHIBIT_RELEASED_RUN,
        .physical_inhibit_configured = true,
    };
    for (int t = 1; t <= 20; ++t) {
        const uint64_t ms = (uint64_t)(100 + t * 10);
        sin.stamp_us = ms * 1000ULL;
        const int64_t cnt = (int64_t)((t * 2) / 5);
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
        const int64_t cnt = (int64_t)((t * 2) / 5);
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
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 501, 1, 35, 12.0f, 810) ==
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
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 502, 1, 35, 12.0f, 840) ==
           KV2_ARM_REJECT_FAULT_ACTIVE);

    /* Feedback loss while armed is also a latched inhibit fault. */
    assert(kv2_control_clear_latch_and_fault(&core, 900));
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 503, 1, 35, 12.0f, 910) ==
           KV2_ARM_REJECT_NONE);
    assert(kv2_control_accept_command(&core, 503, 1, 300, KV2_CMD_VELOCITY_RPM, KV2_OWNER_AUTONOMY, d_zero, r_tgt, 910));
    sin.stamp_us = 920000ULL;
    sin.physical_inhibit = KV2_INHIBIT_UNKNOWN;
    kv2_control_tick(&core, &sin, 920);
    assert(core.state == KV2_STATE_FAULT);
    assert((core.fault_flags & KV2_FAULT_INHIBIT_TRIP) != 0u);
    assert(kv2_control_all_zero_applied(&core));
}

/* Model an independent 10 Hz client even between sparse sensor samples. */
static void tick_with_client(Kv2ControlCore *core, Kv2ControlSensorInput *sensor, uint64_t ms)
{
    while (core->wheel_test.active && core->last_cmd_ms + 100 < core->wheel_test.deadline_ms &&
           core->last_cmd_ms + 100 <= ms) {
        assert(kv2_control_test_keepalive(core, 42, core->wheel_test.keepalive_seq + 1,
                                          core->last_cmd_ms + 100));
    }
    kv2_control_tick(core, sensor, ms);
}

static void test_low_speed_rpm_startup_and_sparse_regulation(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sensor = released_input();

    /* Reproduce the physical test: all four wheels commanded to 10 RPM with
     * approximately 20 PPR encoders and released inhibit input in the model. */
    assert(kv2_control_wheel_test(
               &core, 0x0Fu, KV2_TEST_MODE_RPM, 0, 10.0f, 5000, 42, false, 100) ==
           KV2_TEST_REJECT_NONE);

    /* The four duty paths retain their 4%/tick slew, then reach the measured
     * per-wheel breakaway floors without a false stall during startup. */
    for (uint64_t ms = 110; ms <= 180; ms += 10) {
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
        assert(core.state == KV2_STATE_WHEEL_TEST);
        assert(core.fault_flags == 0u);
    }
    assert(core.applied_duty_pct[KV2_WHEEL_FL] >= KV2_RPM_STARTUP_DUTY_FL_PCT);
    assert(core.applied_duty_pct[KV2_WHEEL_FR] >= KV2_RPM_STARTUP_DUTY_FR_PCT);
    assert(core.applied_duty_pct[KV2_WHEEL_RL] >= KV2_RPM_STARTUP_DUTY_RL_PCT);
    assert(core.applied_duty_pct[KV2_WHEEL_RR] >= KV2_RPM_STARTUP_DUTY_RR_PCT);
    assert(core.applied_duty_pct[KV2_WHEEL_RR] > core.applied_duty_pct[KV2_WHEEL_FL]);

    /* One pulse at ~300ms and the next at ~600ms is the expected 10 RPM
     * signal.  Both pulses must be retained and regulate to approximately the
     * requested RPM rather than being reset as a false zero between pulses. */
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        sensor.encoder_count[i] = 1;
    }
    sensor.stamp_us = 450000ULL;
    tick_with_client(&core, &sensor, 450);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    assert(core.fault_flags == 0u);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        assert(!core.rpm_outputs[i].rpm_valid);
    }

    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        sensor.encoder_count[i] = 2;
    }
    sensor.stamp_us = 750000ULL;
    tick_with_client(&core, &sensor, 750);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    assert(core.fault_flags == 0u);
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        assert(core.rpm_outputs[i].rpm_valid);
        assert(fabsf(core.rpm_outputs[i].measured_rpm - 10.0f) < 0.5f);
    }
}

static void test_low_speed_startup_deadline_and_running_stall(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sensor = released_input();

    /* One count ends startup. A second count establishes the pulse period. */
    assert(kv2_control_wheel_test(
               &core, 0x04u, KV2_TEST_MODE_RPM, 0, 12.0f, 3000, 42, false, 100) ==
           KV2_TEST_REJECT_NONE);
    uint64_t startup_anchor_ms = 0u;
    for (uint64_t ms = 110; ms <= 250; ms += 10) {
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
        if (core.stall_monitoring[KV2_WHEEL_RL]) {
            startup_anchor_ms = core.stall_anchor_ms[KV2_WHEEL_RL];
            break;
        }
    }
    assert(startup_anchor_ms != 0u);
    assert(core.stall_startup[KV2_WHEEL_RL]);

    sensor.encoder_count[KV2_WHEEL_RL] = 1;
    sensor.stamp_us = (startup_anchor_ms + 300u) * 1000ULL;
    tick_with_client(&core, &sensor, startup_anchor_ms + 300u);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    assert(core.fault_flags == 0u);
    assert(!core.rpm_outputs[KV2_WHEEL_RL].rpm_valid);

    sensor.encoder_count[KV2_WHEEL_RL] = 2;
    sensor.stamp_us = (startup_anchor_ms + 643u) * 1000ULL;
    tick_with_client(&core, &sensor, startup_anchor_ms + 643u);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    assert(core.fault_flags == 0u);
    assert(core.rpm_outputs[KV2_WHEEL_RL].rpm_valid);
    assert(!core.stall_startup[KV2_WHEEL_RL]);

    /* Once the initial count threshold has been met, the normal configured
     * 600 ms running timeout is restored; a genuinely frozen encoder still
     * faults at that bounded deadline. */
    sensor.stamp_us = (startup_anchor_ms + 1242u) * 1000ULL;
    tick_with_client(&core, &sensor, startup_anchor_ms + 1242u);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    sensor.stamp_us = (startup_anchor_ms + 1243u) * 1000ULL;
    tick_with_client(&core, &sensor, startup_anchor_ms + 1243u);
    assert(core.state == KV2_STATE_FAULT);
    assert((core.fault_flags & KV2_FAULT_STALL_RL) != 0u);
}

static void test_repeated_low_speed_rpm_tests(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sensor = released_input();

    /* Run two tests through the same core instance.  The second test starts
     * from the continuing encoder counter and must not inherit a stale RPM
     * period from the first test. */
    assert(kv2_control_wheel_test(
               &core, 0x0Fu, KV2_TEST_MODE_RPM, 0, 10.0f, 1000, 42, false, 100) ==
           KV2_TEST_REJECT_NONE);
    for (uint64_t ms = 110; ms <= 1100; ms += 10) {
        if (ms >= 450u) {
            for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
                sensor.encoder_count[i] = 1;
            }
        }
        if (ms >= 750u) {
            for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
                sensor.encoder_count[i] = 2;
            }
        }
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
    }
    assert(core.state == KV2_STATE_DISARMED);
    assert(core.wheel_test.last_result == KV2_TEST_RESULT_COMPLETED);

    assert(kv2_control_wheel_test(
               &core, 0x0Fu, KV2_TEST_MODE_RPM, 0, 10.0f, 1000, 42, false, 1300) ==
           KV2_TEST_REJECT_NONE);
    for (uint64_t ms = 1300; ms <= 2300; ms += 10) {
        if (ms >= 1650u) {
            for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
                sensor.encoder_count[i] = 3;
            }
        }
        if (ms >= 1950u) {
            for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
                sensor.encoder_count[i] = 4;
            }
        }
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
        assert(core.fault_flags == 0u);
        if (ms == 1650u) {
            assert(!core.rpm_outputs[KV2_WHEEL_FL].rpm_valid);
        }
        if (ms == 1950u) {
            assert(core.rpm_outputs[KV2_WHEEL_FL].rpm_valid);
        }
    }
    assert(core.state == KV2_STATE_DISARMED);
    assert(core.wheel_test.last_result == KV2_TEST_RESULT_COMPLETED);
}

static void test_low_speed_genuine_stall_still_faults(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sensor = released_input();

    assert(kv2_control_wheel_test(
               &core, 0x08u, KV2_TEST_MODE_RPM, 0, 10.0f, 5000, 42, false, 100) ==
           KV2_TEST_REJECT_NONE);

    bool fault_seen = false;
    for (uint64_t ms = 110; ms <= 1000; ms += 10) {
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
        if (ms == 700) {
            /* The sparse-pulse allowance must not be shorter than the
             * configured first-pulse window. */
            assert(core.state != KV2_STATE_FAULT);
        }
        if (core.state == KV2_STATE_FAULT) {
            fault_seen = true;
            assert(core.stall_phase[KV2_WHEEL_RR] == KV2_STALL_PHASE_LOST_MOTION);
            assert(core.stall_fault_snapshot_valid[KV2_WHEEL_RR]);
            assert(core.stall_no_progress_ms[KV2_WHEEL_RR] >= cfg.stall_timeout_ms);
            assert(core.stall_no_progress_ms[KV2_WHEEL_RR] < cfg.stall_timeout_ms + KV2_CONTROL_PERIOD_MS);
            assert(core.stall_fault_applied_duty_pct[KV2_WHEEL_RR] >=
                   KV2_RPM_STARTUP_DUTY_RR_PCT);
            assert(core.stall_fault_rpm_outputs[KV2_WHEEL_RR].rpm_valid);
            break;
        }
    }
    assert(fault_seen);
    assert((core.fault_flags & KV2_FAULT_STALL_RR) != 0u);
    assert(kv2_control_all_zero_applied(&core));
}

static void test_recorded_rpm12_slow_progress_and_bounded_loss_of_motion(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sensor = released_input();

    assert(kv2_control_wheel_test(
               &core, 0x0Fu, KV2_TEST_MODE_RPM, 0, 12.0f, 3000, 42, false, 100) ==
           KV2_TEST_REJECT_NONE);

    /* Normalized replay of rpm_12_estimator_fixed.log.  The fault recording
     * had the last FL progress 260 ms before the observed fault, with the two
     * preceding FL pulses about 350 ms apart.  The other pulse spacings are
     * chosen from the recorded 11.5385/8.6931/9.1366 RPM values.  At 1350 ms
     * the old two-count-in-600-ms rule would have timed FL from 740 ms and
     * faulted (610 ms), even though FL progressed again at 1090 ms. */
    for (uint64_t ms = 110; ms <= 1350; ms += KV2_CONTROL_PERIOD_MS) {
        if (ms == 390u) {
            sensor.encoder_count[KV2_WHEEL_FL] = 1;
        } else if (ms == 740u) {
            sensor.encoder_count[KV2_WHEEL_FL] = 2;
        } else if (ms == 1090u) {
            sensor.encoder_count[KV2_WHEEL_FL] = 3;
        }
        if (ms == 570u) {
            sensor.encoder_count[KV2_WHEEL_FR] = 1;
        } else if (ms == 830u) {
            sensor.encoder_count[KV2_WHEEL_FR] = 2;
        } else if (ms == 1090u) {
            sensor.encoder_count[KV2_WHEEL_FR] = 3;
        }
        if (ms == 410u) {
            sensor.encoder_count[KV2_WHEEL_RL] = 1;
        } else if (ms == 750u) {
            sensor.encoder_count[KV2_WHEEL_RL] = 2;
        } else if (ms == 1090u) {
            sensor.encoder_count[KV2_WHEEL_RL] = 3;
        }
        if (ms == 430u) {
            sensor.encoder_count[KV2_WHEEL_RR] = 1;
        } else if (ms == 760u) {
            sensor.encoder_count[KV2_WHEEL_RR] = 2;
        } else if (ms == 1090u) {
            sensor.encoder_count[KV2_WHEEL_RR] = 3;
        }

        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
        assert(core.state == KV2_STATE_WHEEL_TEST);
        assert(core.fault_flags == 0u);
    }

    assert(core.stall_phase[KV2_WHEEL_FL] == KV2_STALL_PHASE_TRACKING);
    assert(core.stall_last_progress_ms[KV2_WHEEL_FL] == 1090u);
    assert(core.stall_last_progress_count[KV2_WHEEL_FL] == 3);
    assert(core.stall_no_progress_ms[KV2_WHEEL_FL] == 260u);
    assert(core.rpm_outputs[KV2_WHEEL_FL].rpm_valid);
    assert(fabsf(core.rpm_outputs[KV2_WHEEL_FL].measured_rpm - 8.6145f) < 0.05f);
    assert(core.rpm_tracking_error[KV2_WHEEL_FL]);
    assert(core.rpm_tracking_error_ms[KV2_WHEEL_FL] > 0u);
    assert(core.applied_duty_pct[KV2_WHEEL_FL] > KV2_RPM_STARTUP_DUTY_FL_PCT);
    assert(core.applied_duty_pct[KV2_WHEEL_RR] > KV2_RPM_STARTUP_DUTY_RR_PCT);

    /* The same slow wheel is now genuinely stopped.  It must fault after the
     * configured 600 ms of complete loss of progress, with the diagnostic
     * snapshot retaining the duty and measured-RPM state at the fault. */
    for (uint64_t ms = 1360; ms <= 1700; ms += KV2_CONTROL_PERIOD_MS) {
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
        if (core.state == KV2_STATE_FAULT) {
            break;
        }
    }
    assert(core.state == KV2_STATE_FAULT);
    assert((core.fault_flags & KV2_FAULT_STALL_FL) != 0u);
    assert(core.stall_phase[KV2_WHEEL_FL] == KV2_STALL_PHASE_LOST_MOTION);
    assert(core.stall_fault_snapshot_valid[KV2_WHEEL_FL]);
    assert(core.stall_last_progress_count[KV2_WHEEL_FL] == 3);
    assert(core.stall_no_progress_ms[KV2_WHEEL_FL] >= cfg.stall_timeout_ms);
    assert(core.stall_fault_applied_duty_pct[KV2_WHEEL_FL] > KV2_RPM_STARTUP_DUTY_FL_PCT);
    assert(core.stall_fault_rpm_outputs[KV2_WHEEL_FL].rpm_valid);
    assert(core.stall_fault_rpm_outputs[KV2_WHEEL_FL].measured_rpm == 0.0f);
    assert(kv2_control_all_zero_applied(&core));
}

static void test_repeated_low_speed_targets_converge(void)
{
    const float targets[] = {10.0f, 12.0f, 7.5f};
    const uint64_t periods_ms[] = {300u, 250u, 400u};

    for (size_t target_index = 0; target_index < sizeof(targets) / sizeof(targets[0]); ++target_index) {
        Kv2Config cfg;
        make_low_speed_cfg(&cfg);
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        Kv2ControlSensorInput sensor = released_input();
        int64_t count = 0;

        for (int repetition = 0; repetition < 2; ++repetition) {
            const uint64_t start_ms = repetition == 0 ? 100u : 1300u;
            const uint64_t deadline_ms = start_ms + 1000u;
            const uint64_t first_pulse_ms = start_ms + 300u;
            const uint64_t pulse_period_ms = periods_ms[target_index];
            assert(kv2_control_wheel_test(
                       &core, 0x0Fu, KV2_TEST_MODE_RPM, 0, targets[target_index], 1000, 42, false,
                       start_ms) == KV2_TEST_REJECT_NONE);

            bool saw_valid_rpm = false;
            float maximum_rpm_error = 0.0f;
            for (uint64_t ms = start_ms + KV2_CONTROL_PERIOD_MS; ms <= deadline_ms;
                 ms += KV2_CONTROL_PERIOD_MS) {
                if (ms >= first_pulse_ms &&
                    ((ms - first_pulse_ms) % pulse_period_ms) == 0u) {
                    count++;
                    for (int wheel = 0; wheel < KV2_WHEEL_COUNT; ++wheel) {
                        sensor.encoder_count[wheel] = count;
                    }
                }
                sensor.stamp_us = ms * 1000ULL;
                tick_with_client(&core, &sensor, ms);
                if (ms < deadline_ms && core.state == KV2_STATE_WHEEL_TEST) {
                    for (int wheel = 0; wheel < KV2_WHEEL_COUNT; ++wheel) {
                        /* A stationary zero-RPM sample before the first pulse
                         * is valid telemetry, but it is not a convergence
                         * observation for this replay. */
                        if (core.rpm_outputs[wheel].rpm_valid &&
                            core.rpm_outputs[wheel].pulse_hz > 0.0f) {
                            saw_valid_rpm = true;
                            const float error = fabsf(
                                core.rpm_outputs[wheel].measured_rpm - targets[target_index]);
                            if (error > maximum_rpm_error) {
                                maximum_rpm_error = error;
                            }
                        }
                    }
                }
            }

            assert(core.state == KV2_STATE_DISARMED);
            assert(core.fault_flags == 0u);
            assert(core.wheel_test.last_result == KV2_TEST_RESULT_COMPLETED);
            assert(saw_valid_rpm);
            assert(maximum_rpm_error < 0.6f);
        }
    }
}

static void test_low_speed_valid_rpm_can_leave_startup_floor(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    Kv2ControlSensorInput sensor = released_input();

    assert(kv2_control_wheel_test(
               &core, 0x01u, KV2_TEST_MODE_RPM, 0, 12.0f, 3000, 42, false, 100) ==
           KV2_TEST_REJECT_NONE);

    /* Establish a valid reciprocal-period estimate at 30 RPM, well above the
     * 12 RPM target.  The old unconditional floor clamp held FL at 22%; the
     * corrected startup-only clamp must let the PI output move below it. */
    for (uint64_t ms = 110; ms <= 390; ms += KV2_CONTROL_PERIOD_MS) {
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
    }
    sensor.encoder_count[KV2_WHEEL_FL] = 1;
    sensor.stamp_us = 400000ULL;
    tick_with_client(&core, &sensor, 400);
    sensor.encoder_count[KV2_WHEEL_FL] = 2;
    sensor.stamp_us = 500000ULL;
    tick_with_client(&core, &sensor, 500);
    assert(core.rpm_outputs[KV2_WHEEL_FL].rpm_valid);
    assert(fabsf(core.rpm_outputs[KV2_WHEEL_FL].measured_rpm - 30.15f) < 0.2f);
    assert(!core.stall_startup[KV2_WHEEL_FL]);

    for (uint64_t ms = 510; ms <= 700; ms += KV2_CONTROL_PERIOD_MS) {
        sensor.stamp_us = ms * 1000ULL;
        tick_with_client(&core, &sensor, ms);
    }
    assert(core.applied_duty_pct[KV2_WHEEL_FL] < KV2_RPM_STARTUP_DUTY_FL_PCT);
    assert(core.state == KV2_STATE_WHEEL_TEST);
    assert(core.fault_flags == 0u);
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
        .physical_inhibit = KV2_INHIBIT_RELEASED_RUN,
        .physical_inhibit_configured = true,
    };

    /* Single wheel FL test for 100ms */
    assert(kv2_control_wheel_test(&core, 0x01u, KV2_TEST_MODE_DUTY, 20, 0.0f, 100, 42, false, 100) ==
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
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 777, 1, 30, 12.0f, 500) ==
           KV2_ARM_REJECT_NONE);
    kv2_control_on_agent_lost(&core, 520);
    assert(core.state == KV2_STATE_STOP_LATCHED);
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH, 778, 1, 30, 12.0f, 530) ==
           KV2_ARM_REJECT_STOP_LATCHED);
}

static void test_motion_bounds(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    cfg.generation = 5;
    Kv2ConfigBlob blob;
    kv2_config_to_blob(&cfg, &blob);
    blob.reserved_v1 = 2;
    blob.crc32 = kv2_crc32(&blob, offsetof(Kv2ConfigBlob, crc32));
    assert(kv2_config_from_blob(&blob, &cfg));
    kv2_config_to_blob(&cfg, &blob);
    assert(blob.reserved_v1 == 0);
    cfg.max_duty_pct = 36;
    assert(!kv2_config_validate(&cfg));
    cfg.max_duty_pct = 25;
    cfg.watchdog_ms = 301;
    assert(!kv2_config_validate(&cfg));
    cfg.watchdog_ms = 200;
    cfg.reversal_deadtime_ms = 79;
    assert(!kv2_config_validate(&cfg));
    cfg.reversal_deadtime_ms = 100;
    cfg.stall_timeout_ms = 601;
    assert(!kv2_config_validate(&cfg));
    cfg.stall_timeout_ms = 400;
    assert(kv2_config_validate(&cfg));
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH,
                           1, cfg.revision, 26, 60, 0) == KV2_ARM_REJECT_INVALID_LIMITS);
    for (int sign = -1; sign <= 1; sign += 2) {
        for (int duty = 26; duty <= 100; ++duty) {
            assert(kv2_control_wheel_test(&core, 15, KV2_TEST_MODE_DUTY, sign * duty, 0,
                                           1000, 42, false, 0) == KV2_TEST_REJECT_INVALID_ARGS);
        }
    }
    assert(kv2_control_wheel_test(&core, 15, KV2_TEST_MODE_DUTY, -25, 0, 1000, 42, false, 0) == 0);
    Kv2ControlSensorInput in = released_input();
    for (int t = 10; t <= 100; t += 10) {
        in.stamp_us = t * 1000;
        kv2_control_tick(&core, &in, t);
    }
    for (int i = 0; i < 4; ++i) assert(core.applied_duty_pct[i] == -25);
    assert(!kv2_control_test_keepalive(&core, 41, 1, 110));
    assert(kv2_control_test_keepalive(&core, 42, 1, 120));
    assert(!kv2_control_test_keepalive(&core, 42, 1, 150));
    assert(!kv2_control_test_keepalive(&core, 42, 2, 320));
    in.stamp_us = 320000;
    kv2_control_tick(&core, &in, 320);
    assert(core.fault_flags & KV2_FAULT_WATCHDOG);
    assert(core.wheel_test.last_result == KV2_TEST_RESULT_FAULTED);
    assert(kv2_control_all_zero_applied(&core));
}

static void test_first_pulse_only(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    Kv2ControlSensorInput in = released_input();
    kv2_control_init(&core, &cfg, true);
    assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_RPM, 0, 3, 3000, 42, false, 0)
           == KV2_TEST_REJECT_INVALID_ARGS);
    assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_RPM, 0, 5.5f, 3000, 42, false, 0) == 0);
    in.stamp_us = 10000;
    tick_with_client(&core, &in, 10);
    assert(core.startup_window_ms[0] == 699);
    in.encoder_count[0] = 1;
    in.stamp_us = 650000;
    tick_with_client(&core, &in, 650);
    assert(!core.stall_startup[0] && !core.fault_flags);
    in.stamp_us = 1250000;
    tick_with_client(&core, &in, 1250);
    assert(core.fault_flags & KV2_FAULT_STALL_FL);
    cfg.encoder_ppr[0] = 1;
    kv2_control_init(&core, &cfg, true);
    /* Exercise the defensive cap independently of command admission. */
    core.target_rpm[0] = 1;
    assert(kv2_startup_stall_window_ms(&core, 0) == 5000);
    core.target_rpm[0] = 0;
    assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_RPM, 0, 1, 5000, 42, false, 0)
           == KV2_TEST_REJECT_INVALID_ARGS);
}

static void test_legacy_rpm_readback(void)
{
    Kv2Config old, restored;
    make_low_speed_cfg(&old);
    old.generation = 8;
    old.max_rpm = 75;
    old.max_duty_pct = 25;
    old.watchdog_ms = 200;
    Kv2ConfigBlob blob;
    kv2_config_to_blob(&old, &blob);
    assert(kv2_config_from_blob(&blob, &restored));
    assert(!restored.persisted && restored.max_rpm == KV2_PROFILE_MAX_RPM);
    assert(restored.watchdog_ms == 200 && restored.max_duty_pct == 25);
    assert(restored.encoder_ppr[0] == old.encoder_ppr[0] && blob.max_rpm == 75);
    assert(!kv2_ground_profile_matches(&restored));
    old.max_rpm = 151;
    kv2_config_to_blob(&old, &blob);
    assert(!kv2_config_from_blob(&blob, &restored));
}

static void test_rpm_envelope(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    cfg.max_rpm = 75;
    assert(!kv2_config_validate(&cfg));
    cfg.max_rpm = 12;
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 42,
                           cfg.revision, 35, 13, 0) == KV2_ARM_REJECT_INVALID_LIMITS);
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 42,
                           cfg.revision, 25, 12, 0) == KV2_ARM_REJECT_INVALID_LIMITS);
    assert(kv2_control_arm(&core, KV2_ARM_AUTONOMY_RPM, KV2_OWNER_AUTONOMY, 42,
                           cfg.revision, 35, 12, 0) == 0);
    int16_t zero[4] = {0};
    float rpm[4] = {0, 12, 0, 12};
    assert(kv2_control_accept_command(&core, 42, 1, 300, KV2_CMD_VELOCITY_RPM,
                                      KV2_OWNER_AUTONOMY, zero, rpm, 10));
    rpm[2] = -5;
    assert(!kv2_control_accept_command(&core, 42, 2, 300, KV2_CMD_VELOCITY_RPM,
                                       KV2_OWNER_AUTONOMY, zero, rpm, 20));
    assert(core.last_cmd_ms == 10 && core.last_seq == 1);
}

static void test_finite_boundaries(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    for (int sign = -1; sign <= 1; sign += 2) {
        Kv2ControlSensorInput in = released_input();
        kv2_control_init(&core, &cfg, true);
        assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_DUTY, sign * 36, 0,
                                       1000, 42, false, 0) == KV2_TEST_REJECT_INVALID_ARGS);
        assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_DUTY, sign * 35, 0,
                                       1000, 42, false, 0) == 0);
        for (int ms = 10; ms <= 290; ms += 10) {
            in.stamp_us = ms * 1000;
            kv2_control_tick(&core, &in, ms);
        }
        kv2_control_tick(&core, &in, 299);
        assert(core.applied_duty_pct[0] == sign * 35);
        assert(!kv2_control_test_keepalive(&core, 42, 1, 300));
        kv2_control_tick(&core, &in, 300);
        assert(core.fault_flags == KV2_FAULT_WATCHDOG && kv2_control_all_zero_applied(&core));
        assert(!kv2_control_test_keepalive(&core, 42, 2, 301));
    }
    for (int reason = 0; reason < 3; ++reason) {
        kv2_control_init(&core, &cfg, true);
        Kv2ControlSensorInput in = released_input();
        assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_DUTY, 5, 0, 1000, 42, false, 100) == 0);
        kv2_control_tick(&core, &in, 100);
        assert(core.applied_duty_pct[0] > 0);
        if (reason == 0) {
            kv2_control_on_agent_lost(&core, 110);
            assert(core.state == KV2_STATE_STOP_LATCHED);
        } else if (reason == 1) {
            kv2_control_tick(&core, NULL, 110);
            assert(core.fault_flags & KV2_FAULT_INHIBIT_TRIP);
        } else {
            tick_with_client(&core, &in, 400);
            assert(core.fault_flags & KV2_FAULT_ENCODER_HW);
        }
        assert(kv2_control_all_zero_applied(&core));
        assert(!kv2_control_test_keepalive(&core, 42, 10, 410));
    }
}

static void test_lease_expiry_in_every_motion_mode(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    for (int mode = 0; mode < 4; ++mode) {
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        Kv2ControlSensorInput in = released_input();
        const bool rpm = mode & 1;
        const bool finite = mode >= 2;
        if (finite) {
            assert(kv2_control_wheel_test(&core, 1, rpm ? KV2_TEST_MODE_RPM : KV2_TEST_MODE_DUTY,
                                          35, 12, 2000, 42, false, 0) == KV2_TEST_REJECT_NONE);
        } else {
            const int16_t duty[4] = {35, 0, 0, 0};
            const float targets[4] = {12, 0, 0, 0};
            const uint8_t owner = rpm ? KV2_OWNER_AUTONOMY : KV2_OWNER_MANUAL_BENCH;
            assert(kv2_control_arm(&core, rpm ? KV2_ARM_AUTONOMY_RPM : KV2_ARM_BENCH_DUTY,
                                   owner, 42, cfg.revision, 35, 12, 0) == KV2_ARM_REJECT_NONE);
            assert(kv2_control_accept_command(&core, 42, 1, 5000,
                    rpm ? KV2_CMD_VELOCITY_RPM : KV2_CMD_BENCH_DUTY, owner, duty, targets, 0));
        }
        for (int t = 10; t <= 300; ++t) {
            in.stamp_us = 1000ULL * t;
            kv2_control_tick(&core, &in, t);
            if (t < 300) assert(core.applied_duty_pct[0] > 0 && core.applied_duty_pct[0] <= 35);
        }
        assert(core.state == KV2_STATE_FAULT && core.fault_flags == KV2_FAULT_WATCHDOG);
        assert(kv2_control_all_zero_applied(&core));
    }
}

static void test_all_output_paths(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    for (int mode = 0; mode < 4; ++mode) {
        for (int failure = 0; failure < 5; ++failure) {
            Kv2ControlCore core;
            kv2_control_init(&core, &cfg, true);
            Kv2ControlSensorInput in = released_input();
            const bool rpm = mode & 1;
            const bool finite = mode >= 2;
            const int16_t duty[4] = {1, 0, 0, 0};
            const float targets[4] = {12, 0, 0, 0};
            if (finite) {
                assert(kv2_control_wheel_test(&core, 1, rpm ? KV2_TEST_MODE_RPM : KV2_TEST_MODE_DUTY,
                                               1, 12, 2000, 42, false, 0) == 0);
            } else {
                assert(kv2_control_arm(&core, rpm ? KV2_ARM_AUTONOMY_RPM : KV2_ARM_BENCH_DUTY,
                                       KV2_OWNER_CALIBRATION, 42, cfg.revision, 35, 12.0f, 0) == 0);
            }
            if (failure == 0) in.physical_inhibit_configured = false;
            if (failure == 1) in.physical_inhibit = KV2_INHIBIT_UNKNOWN;
            if (failure == 2) in.physical_inhibit = KV2_INHIBIT_ASSERTED_STOP;
            for (int t = 10; t <= 610; t += 10) {
                if (!finite) {
                    assert(kv2_control_accept_command(&core, 42, t, 300,
                           rpm ? KV2_CMD_VELOCITY_RPM : KV2_CMD_BENCH_DUTY,
                           KV2_OWNER_CALIBRATION, duty, targets, t));
                }
                if (failure == 3 && t == 200) in.encoder_valid[0] = false;
                in.stamp_us = t * 1000;
                tick_with_client(&core, &in, t);
                if (core.state == KV2_STATE_FAULT) {
                    assert(t == (failure < 3 ? 10 : failure == 3 ? 200 : 610));
                    break;
                }
                assert(core.applied_duty_pct[0] > 0 && core.applied_duty_pct[0] <= 35);
            }
            assert(core.fault_flags & (failure < 3 ? KV2_FAULT_INHIBIT_TRIP :
                                       failure == 3 ? KV2_FAULT_ENCODER_HW : KV2_FAULT_STALL_FL));
            assert(kv2_control_all_zero_applied(&core));
        }
    }
}

/* Exercise the exact manual owner/mode and finite all-wheel duty service.
 * Other wheels keep counting, the host keeps renewing and one wheel freezes. */
static void test_noncounting_encoder_in_manual_and_finite_duty(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    const int16_t duty[4] = {1, -1, 1, -1};
    const float rpm[4] = {0};
    for (int finite = 0; finite <= 1; ++finite) {
        for (int frozen = 0; frozen < KV2_WHEEL_COUNT; ++frozen) {
            for (int initial_pulse = 0; initial_pulse <= 1; ++initial_pulse) {
                Kv2ControlCore core;
                kv2_control_init(&core, &cfg, true);
                Kv2ControlSensorInput in = released_input();
                if (finite) {
                    assert(kv2_control_wheel_test(&core, 15, KV2_TEST_MODE_DUTY,
                           -1, 0, 2000, 42, false, 0) == KV2_TEST_REJECT_NONE);
                } else {
                    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH,
                           42, cfg.revision, 35, 12, 0) == KV2_ARM_REJECT_NONE);
                }
                const int anchor = initial_pulse ? 100 : 10;
                for (int t = 10; t <= anchor + 600; ++t) {
                    if (!finite && (t == 10 || t % 100 == 0)) {
                        assert(kv2_control_accept_command(&core, 42, t, 300, KV2_CMD_BENCH_DUTY,
                               KV2_OWNER_MANUAL_BENCH, duty, rpm, t));
                    }
                    if (t % 100 == 0) {
                        for (int w = 0; w < KV2_WHEEL_COUNT; ++w) {
                            if (w != frozen || (initial_pulse && t == 100)) in.encoder_count[w]++;
                        }
                    }
                    in.stamp_us = t * 1000ULL;
                    tick_with_client(&core, &in, t);
                    if (t < anchor + 600) {
                        assert(core.state == (finite ? KV2_STATE_WHEEL_TEST : KV2_STATE_ACTIVE_DUTY));
                        assert(core.applied_duty_pct[frozen] != 0);
                        assert(core.startup_window_ms[frozen] == cfg.stall_timeout_ms);
                        assert(core.stall_startup[frozen] == (!initial_pulse || t < 100));
                    }
                }
                assert(core.state == KV2_STATE_FAULT);
                assert(core.fault_flags == ((uint32_t)KV2_FAULT_STALL_FL << frozen));
                assert(core.stall_no_progress_ms[frozen] == 600);
                assert(kv2_control_all_zero_applied(&core));
                if (finite) assert(core.wheel_test.last_result == KV2_TEST_RESULT_FAULTED);
            }
        }
    }
}

static void test_arm_limits_do_not_fall_back_on_invalid_input(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    const float invalid[] = {-1, 0.5f, 13, NAN, INFINITY};
    for (size_t i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH,
               42, cfg.revision, 35, invalid[i], 0) == KV2_ARM_REJECT_INVALID_LIMITS);
        assert(core.state == KV2_STATE_DISARMED && core.session_id == 0);
    }
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH,
           42, cfg.revision, 36, 12, 0) == KV2_ARM_REJECT_INVALID_LIMITS);
    assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH,
           42, cfg.revision, 0, 0, 0) == KV2_ARM_REJECT_NONE);
    assert(core.session_max_duty_pct == 35 && core.session_max_rpm == 12);
}

static void test_wheel_polarity_once(void)
{
    /* Independent fixtures in wire order: forward, reverse, left, right. */
    const int16_t logical[][4] = {
        {20,20,20,20}, {-20,-20,-20,-20}, {-20,20,-20,20}, {20,-20,20,-20}
    };
    const int expected[][4] = {
        {20,-20,20,-20}, {-20,20,-20,20}, {-20,-20,-20,-20}, {20,20,20,20}
    };
    assert(KV2_WHEEL_FL == 0 && KV2_WHEEL_FR == 1 && KV2_WHEEL_RL == 2 && KV2_WHEEL_RR == 3);
    Kv2Config cfg;
    make_calibrated_cfg(&cfg);
    const float zero[4] = {0};
    int directed;
    for (int row = 0; row < 4; ++row) {
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        Kv2ControlSensorInput in = released_input();
        assert(kv2_control_arm(&core, KV2_ARM_BENCH_DUTY, KV2_OWNER_MANUAL_BENCH,
                               42, cfg.revision, 35, 0, 0) == KV2_ARM_REJECT_NONE);
        assert(kv2_control_accept_command(&core, 42, 1, 300, KV2_CMD_BENCH_DUTY,
                                         KV2_OWNER_MANUAL_BENCH, logical[row], zero, 1));
        for (int ms = 10; ms <= 60; ms += 10) {
            in.stamp_us = ms * 1000ULL;
            kv2_control_tick(&core, &in, ms);
        }
        for (int i = 0; i < 4; ++i) {
            assert(core.applied_duty_pct[i] == logical[row][i]);
            assert(kv2_bridge_duty(core.applied_duty_pct[i], cfg.motor_invert[i], &directed));
            assert(directed == expected[row][i]);
            assert(core.rpm_outputs[i].dir_estimate ==
                   (logical[row][i] > 0 ? KV2_DIR_FORWARD : KV2_DIR_REVERSE));
        }
    }
    assert(kv2_bridge_duty(0, 1, &directed) && directed == 0);
    assert(!kv2_bridge_duty(-36, 1, &directed) && directed == 0);
    assert(!kv2_bridge_duty(36, 0, &directed) && directed == 0);
    assert(!kv2_bridge_duty(20, 2, &directed) && directed == 0);
}

static void test_imu_decode_and_identity(void)
{
    assert(kv2_imu_type(true, 0x68) == KV2_MPU6050);
    assert(kv2_imu_type(true, 0x70) == KV2_MPU6500);
    assert(!kv2_imu_type(false, 0x70) && !kv2_imu_type(true, 0xff));
    const uint8_t bytes[] = {0x40,0, 0xc0,0, 0,0, 0,0, 0,131, 0xff,125, 0,0};
    int16_t a[3], g[3], t;
    float m[3], r[3], c;
    assert(!kv2_imu_decode(0x70, NULL, a,g,&t,m,r,&c));
    assert(kv2_imu_decode(0x70, bytes, a,g,&t,m,r,&c));
    assert(m[0] == 9.80665f && m[1] == -m[0] && m[2] == 0 && c == 21);
    assert(fabsf(r[0]-0.017453293f)<1e-6f && r[1] == -r[0] && r[2] == 0);
    assert(kv2_imu_decode(0x68, bytes, a,g,&t,m,r,&c) && c == 36.53f);
}

static void test_imu_deadlines(void)
{
    uint64_t next = 25, last = 0;
    uint32_t missed = 0, old = 0, current = 0;
    for (uint64_t now = 10; now <= 10000; now += 10) {
        if (now - last >= 25) { last = now; ++old; }
        if (kv2_due(now, &next, 25, &missed)) ++current;
    }
    assert(old == 333 && current == 400 && !missed);
    assert(kv2_due(10101, &next, 25, &missed) && missed == 3 && next == 10125);
    assert(!kv2_due(10101, &next, 25, &missed));
}

static void test_optional_range_boundaries(void)
{
    Kv2Echo echo = {.fired = 100, .waiting = true};
    uint16_t mm = 999;
    kv2_echo_edge(&echo, 101, false);
    assert(!kv2_echo_poll(&echo, 102, &mm));
    kv2_echo_edge(&echo, 200, true);
    kv2_echo_edge(&echo, 300, true);
    kv2_echo_edge(&echo, 2200, false);
    assert(kv2_echo_poll(&echo, 2400, &mm) && mm == 343);
    assert(!kv2_echo_poll(&echo, 3000, &mm));
    echo = (Kv2Echo){.fired = 100, .waiting = true};
    kv2_echo_edge(&echo, 200, true);
    assert(!kv2_echo_poll(&echo, 30099, &mm));
    kv2_echo_edge(&echo, 30100, false);
    assert(kv2_echo_poll(&echo, 30100, &mm) && !mm);
    assert(KV2_SONAR_INTERVAL_US > KV2_ECHO_TIMEOUT_US);
    assert(kv2_tof_mm(11 << 3, 350) == 350);
    assert(!kv2_tof_mm(0, 350) && !kv2_tof_mm(11 << 3, 8190));
}

static void test_stop_survives_disarm_and_disconnect(void)
{
    Kv2Config cfg;
    make_calibrated_cfg(&cfg);
    Kv2ControlCore core;
    kv2_control_init(&core, &cfg, true);
    kv2_control_stop(&core, true, 1);
    kv2_control_stop(&core, false, 2);
    assert(core.state == KV2_STATE_STOP_LATCHED);
    kv2_control_on_agent_lost(&core, 3);
    assert(core.state == KV2_STATE_STOP_LATCHED);
    assert(kv2_control_clear_latch_and_fault(&core, 4));
    assert(core.state == KV2_STATE_DISARMED);
    kv2_control_latch_fault(&core, KV2_FAULT_IMU_HW, 5);
    assert(!kv2_control_clear_latch_and_fault(&core, 6));
    assert(core.state == KV2_STATE_FAULT && core.fault_flags == KV2_FAULT_IMU_HW);
}

static void test_lease_never_extends_a_short_request(void)
{
    Kv2Config cfg;
    make_calibrated_cfg(&cfg);
    for (int rpm = 0; rpm < 2; ++rpm) {
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        const int16_t duty[4] = {0};
        const float targets[4] = {0};
        const int owner = rpm ? KV2_OWNER_AUTONOMY : KV2_OWNER_MANUAL_BENCH;
        const int mode = rpm ? KV2_CMD_VELOCITY_RPM : KV2_CMD_BENCH_DUTY;
        assert(kv2_control_arm(&core, rpm ? KV2_ARM_AUTONOMY_RPM : KV2_ARM_BENCH_DUTY,
                               owner, 11, cfg.revision, 35, 12, 1) == KV2_ARM_REJECT_NONE);
        for (int lease = 0; lease < 50; ++lease) {
            assert(!kv2_control_accept_command(&core, 11, 1, lease, mode, owner, duty, targets, 2));
            assert(core.last_cmd_ms == 1 && core.last_seq == 0);
        }
        assert(kv2_control_accept_command(&core, 11, 1, 50, mode, owner, duty, targets, 3));
        assert(core.effective_lease_ms == 50);
        assert(!kv2_control_accept_command(&core, 11, 2, 300, mode, owner, duty, targets, 53));
    }
}

static void test_config_write_allowlist(void)
{
    for (int op = 0; op <= UINT8_MAX; ++op) {
        assert(kv2_config_is_write((uint8_t)op) == (op >= 1 && op <= 3));
    }
}

static void test_stop_sequences_and_fault_combinations(void)
{
    Kv2Config cfg;
    kv2_config_defaults(&cfg);
    /* Every sequence of eight events, four possibilities per event. */
    for (unsigned sequence = 0; sequence < 65536u; ++sequence) {
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        kv2_control_stop(&core, true, 1);
        for (unsigned i = 0; i < 8; ++i) {
            switch ((sequence >> (2u * i)) & 3u) {
            case 0: kv2_control_stop(&core, false, 2 + i); break;
            case 1: kv2_control_stop(&core, true, 2 + i); break;
            case 2: kv2_control_on_agent_lost(&core, 2 + i); break;
            case 3: kv2_control_apply_config(&core, &cfg); break;
            }
            assert(core.state == KV2_STATE_STOP_LATCHED);
            assert(core.session_id == 0 && kv2_control_all_zero_applied(&core));
        }
    }
    const uint32_t persistent = KV2_FAULT_PWM_INIT | KV2_FAULT_PWM_WRITE |
                                KV2_FAULT_IMU_HW | KV2_FAULT_ENCODER_HW;
    for (uint32_t mask = 1; mask < (KV2_FAULT_CONFIG_INVALID << 1); ++mask) {
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        kv2_control_latch_fault(&core, mask, 1);
        kv2_control_stop(&core, false, 2);
        assert(core.state == KV2_STATE_FAULT);
        bool cleared = kv2_control_clear_latch_and_fault(&core, 3);
        assert(cleared == ((mask & persistent) == 0));
        assert(core.state == (cleared ? KV2_STATE_DISARMED : KV2_STATE_FAULT));
        assert(core.fault_flags == (cleared ? 0 : mask));
    }
}

static void test_encoder_progress_requires_new_sample(void)
{
    Kv2Config cfg;
    make_low_speed_cfg(&cfg);
    for (int scenario = 0; scenario < 3; ++scenario) {
        Kv2ControlCore core;
        kv2_control_init(&core, &cfg, true);
        Kv2ControlSensorInput in = released_input();
        assert(kv2_control_wheel_test(&core, 1, KV2_TEST_MODE_DUTY,
                                      35, 0, 2000, 42, false, 100) == KV2_TEST_REJECT_NONE);
        kv2_control_tick(&core, &in, 100);
        kv2_control_tick(&core, &in, 110);  /* It is normal to reuse an unchanged sample. */
        assert(core.applied_duty_pct[0] > 0);
        in.encoder_count[0]++;
        if (scenario == 1) in.stamp_us--;
        if (scenario == 2) in.stamp_us += 10000;
        kv2_control_tick(&core, &in, 120);
        if (scenario == 2) {
            assert(core.applied_duty_pct[0] > 0 && !core.stall_startup[0]);
        } else {
            assert(core.fault_flags & KV2_FAULT_ENCODER_HW);
            assert(kv2_control_all_zero_applied(&core));
        }
    }
}

int main(void)
{
    test_encoder_progress_requires_new_sample();
    test_stop_sequences_and_fault_combinations();
    test_config_write_allowlist();
    test_stop_survives_disarm_and_disconnect();
    test_lease_never_extends_a_short_request();
    test_config_crc_and_bounds();
    test_rpm_estimator_sparse_and_reset();
    test_wheel_polarity_once();
    test_imu_decode_and_identity();
    test_imu_deadlines();
    test_optional_range_boundaries();
    test_arm_watchdog_reversal_and_stop();
    test_closed_loop_pid_and_stall_and_inhibit();
    test_low_speed_rpm_startup_and_sparse_regulation();
    test_low_speed_startup_deadline_and_running_stall();
    test_repeated_low_speed_rpm_tests();
    test_low_speed_genuine_stall_still_faults();
    test_recorded_rpm12_slow_progress_and_bounded_loss_of_motion();
    test_repeated_low_speed_targets_converge();
    test_low_speed_valid_rpm_can_leave_startup_floor();
    test_wheel_test_and_agent_loss();
    test_motion_bounds();
    test_first_pulse_only();
    test_finite_boundaries();
    test_lease_expiry_in_every_motion_mode();
    test_legacy_rpm_readback();
    test_rpm_envelope();
    test_all_output_paths();
    test_noncounting_encoder_in_manual_and_finite_duty();
    test_arm_limits_do_not_fall_back_on_invalid_input();
    puts("PASS: all firmware core C control/estimator/PID/NVS-codec/safety tests");
    return 0;
}
