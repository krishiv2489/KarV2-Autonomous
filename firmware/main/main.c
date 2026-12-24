#include "karv2/imu.h"
#include <inttypes.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_random.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include <rcl/error_handling.h>
#include <rcl/rcl.h>
#include <rclc/executor.h>
#include <rclc/rclc.h>
#include <rmw_microros/rmw_microros.h>
#include <rmw_microxrcedds_c/config.h>

#include <karv2_interfaces/msg/imu_raw.h>
#include <karv2_interfaces/msg/mcu_status.h>
#include <karv2_interfaces/msg/wheel_command.h>
#include <karv2_interfaces/msg/wheel_state.h>
#include <karv2_interfaces/srv/mcu_arm.h>
#include <karv2_interfaces/srv/mcu_config.h>
#include <karv2_interfaces/srv/mcu_stop.h>
#include <karv2_interfaces/srv/mcu_wheel_test.h>

#include "esp32_serial_transport.h"
#include "karv2/config_store.h"
#include "karv2/control_core.h"
#include "karv2/hw_pins.h"
#include "motor_hw.h"
#include "nvs_store.h"
#include "sensors_hw.h"
#include "ranges.h"
#ifdef KV2_RANGES
#include <karv2_interfaces/msg/range_sample.h>
#endif

#if !defined(RMW_UXRCE_TRANSPORT_CUSTOM)
#error "micro-ROS must be configured with RMW_UXRCE_TRANSPORT=custom"
#endif

typedef enum {
    UROS_WAITING_AGENT = 0,
    UROS_AGENT_AVAILABLE,
    UROS_AGENT_CONNECTED,
    UROS_AGENT_DISCONNECTED,
} UrosAgentState;

static Kv2ControlCore g_control;
static Kv2SensorContext g_sensors;
static SemaphoreHandle_t g_ctrl_mutex = NULL;
static uint64_t g_boot_id = 0u;
static bool g_config_busy = false;
static size_t g_uart_port = UART_NUM_0;

/* Pre-allocated micro-ROS message buffers (zero dynamic heap alloc in loops). */
static karv2_interfaces__msg__WheelCommand s_cmd_msg;
static karv2_interfaces__msg__WheelState s_wheel_state_msg;
static karv2_interfaces__msg__McuStatus s_status_msg;
static karv2_interfaces__msg__ImuRaw s_imu_msg;

static karv2_interfaces__srv__McuArm_Request s_arm_req;
static karv2_interfaces__srv__McuArm_Response s_arm_res;
static karv2_interfaces__srv__McuStop_Request s_stop_req;
static karv2_interfaces__srv__McuStop_Response s_stop_res;
static karv2_interfaces__srv__McuConfig_Request s_cfg_req;
static karv2_interfaces__srv__McuConfig_Response s_cfg_res;
static karv2_interfaces__srv__McuWheelTest_Request s_test_req;
static karv2_interfaces__srv__McuWheelTest_Response s_test_res;

static uint64_t now_us(void)
{
    return (uint64_t)esp_timer_get_time();
}

static uint64_t now_ms(void)
{
    return now_us() / 1000ULL;
}

static void lock_ctrl(void)
{
    xSemaphoreTake(g_ctrl_mutex, portMAX_DELAY);
}

static void unlock_ctrl(void)
{
    xSemaphoreGive(g_ctrl_mutex);
}

/* Physical output cache, accessed only with g_ctrl_mutex held. */
static int16_t prev_duty[KV2_WHEEL_COUNT];
static bool prev_active;

static void record_write_locked(const int16_t duty[KV2_WHEEL_COUNT])
{
    /* Start reversal timing after the PWM update, rounding up to a millisecond. */
    const uint64_t zero_ms = (now_us() + 999ULL) / 1000ULL;
    prev_active = false;
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (prev_duty[i] && !duty[i]) {
            g_control.zero_since_ms[i] = zero_ms;
        }
        prev_duty[i] = duty[i];
        prev_active |= duty[i] != 0;
    }
}

static bool disable_locked(void)
{
    const int16_t zero[KV2_WHEEL_COUNT] = {0};
    if (!kv2_motor_hw_force_zero()) {
        g_control.motor_output_ready = false;
        kv2_control_latch_fault(&g_control, KV2_FAULT_PWM_WRITE, now_ms());
        return false;
    }
    record_write_locked(zero);
    return true;
}

static void motor_task(void *arg)
{
    (void)arg;
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(KV2_CONTROL_PERIOD_MS);

    for (;;) {
        Kv2SensorSnapshot sens;
        if (!kv2_sensors_get_snapshot(&g_sensors, &sens)) {
            memset(&sens, 0, sizeof(sens));
        }
        /* Serialize the sampled decision and LEDC write with STOP and service callbacks. */
        lock_ctrl();
        const uint8_t inhibit = kv2_motor_hw_read_inhibit();
        const uint64_t t_ms = now_ms();

        Kv2ControlSensorInput cin = {
            .stamp_us = sens.stamp_us,
            .physical_inhibit = inhibit,
#ifdef CONFIG_KARV2_INHIBIT_GPIO_ENABLED
            .physical_inhibit_configured = true,
#else
            .physical_inhibit_configured = false,
#endif
        };
        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            cin.encoder_count[i] = sens.encoder_count[i];
            cin.encoder_valid[i] = sens.encoder_valid[i];
        }

        int16_t target_duty[KV2_WHEEL_COUNT] = {0};
        uint8_t invert[KV2_WHEEL_COUNT] = {0};
        bool should_apply = false;
        bool is_faulted = false;

        kv2_control_tick(&g_control, &cin, t_ms);
        memcpy(target_duty, g_control.applied_duty_pct, sizeof(target_duty));
        memcpy(invert, g_control.config.motor_invert, sizeof(invert));
        is_faulted = !g_control.motor_output_ready || (g_control.state == KV2_STATE_FAULT);
        const bool any_nonzero = (target_duty[0] != 0 || target_duty[1] != 0 ||
                                  target_duty[2] != 0 || target_duty[3] != 0);
        if (memcmp(target_duty, prev_duty, sizeof(prev_duty)) != 0 ||
            (prev_active && !any_nonzero) ||
            (is_faulted && prev_active)) {
            should_apply = true;
        }

        if (should_apply) {
            if (is_faulted) {
                (void)disable_locked();
            } else if (!kv2_motor_hw_apply(target_duty, invert)) {
                (void)disable_locked();
                g_control.motor_output_ready = false;
                kv2_control_latch_fault(&g_control, KV2_FAULT_PWM_WRITE, now_ms());
            } else {
                record_write_locked(target_duty);
            }
        }

        unlock_ctrl();
        vTaskDelayUntil(&last_wake, period_ticks > 0 ? period_ticks : 1);
    }
}

static void on_wheel_command(const void *msgin)
{
    const karv2_interfaces__msg__WheelCommand *cmd =
        (const karv2_interfaces__msg__WheelCommand *)msgin;
    if (cmd == NULL) {
        return;
    }
    lock_ctrl();
    const bool accepted = kv2_control_accept_command(
        &g_control,
        cmd->session_id,
        cmd->seq,
        cmd->lease_ms,
        cmd->mode,
        cmd->owner_id,
        cmd->duty_pct,
        cmd->target_rpm,
        now_ms());
    if (accepted && (cmd->mode == KV2_CMD_STOP_LATCH || cmd->mode == KV2_CMD_DISARM_NEUTRAL)) {
        (void)disable_locked();
    }
    unlock_ctrl();
}

static void on_arm_service(const void *req_ptr, void *res_ptr)
{
    const karv2_interfaces__srv__McuArm_Request *req =
        (const karv2_interfaces__srv__McuArm_Request *)req_ptr;
    karv2_interfaces__srv__McuArm_Response *res =
        (karv2_interfaces__srv__McuArm_Response *)res_ptr;

    lock_ctrl();
    Kv2ArmReject rej;
    if (g_config_busy || kv2_motor_hw_read_inhibit() != KV2_INHIBIT_RELEASED_RUN) {
        rej = KV2_ARM_REJECT_MOTOR_HW_NOT_READY;
    } else if (req->mode == KV2_ARM_AUTONOMY_RPM && !kv2_ground_profile_matches(&g_control.config)) {
        /* No autonomous RPM authority without loaded evidence. Finite commissioning uses its own service. */
        rej = KV2_ARM_REJECT_INVALID_LIMITS;
    } else {
        rej = kv2_control_arm(
            &g_control,
            req->mode,
            req->owner_id,
            req->session_id,
            req->expected_config_rev,
            req->max_duty_pct,
            req->max_rpm,
            now_ms());
    }
    res->accepted = (rej == KV2_ARM_REJECT_NONE);
    res->reject_reason = (uint8_t)rej;
    res->state = (uint8_t)g_control.state;
    res->owner_id = g_control.owner_id;
    res->request_id = req->request_id;
    res->active_session_id = g_control.session_id;
    res->config_rev = g_control.config.revision;
    res->boot_id = g_boot_id;
    unlock_ctrl();
}

static void on_stop_service(const void *req_ptr, void *res_ptr)
{
    const karv2_interfaces__srv__McuStop_Request *req =
        (const karv2_interfaces__srv__McuStop_Request *)req_ptr;
    karv2_interfaces__srv__McuStop_Response *res =
        (karv2_interfaces__srv__McuStop_Response *)res_ptr;

    lock_ctrl();
    const uint64_t t_ms = now_ms();
    kv2_control_stop(&g_control, req->latch_stop, t_ms);
    bool ok = disable_locked();
    if (req->latch_stop && req->clear_latch_and_fault) {
        ok = false;  /* STOP wins, reject contradictory clear. */
    } else if (ok && req->clear_latch_and_fault) {
        ok = kv2_control_clear_latch_and_fault(&g_control, t_ms);
    }
    res->accepted = ok;
    res->state = (uint8_t)g_control.state;
    res->request_id = req->request_id;
    res->fault_flags = g_control.fault_flags;
    res->boot_id = g_boot_id;
    unlock_ctrl();
}

static void fill_cfg_response(karv2_interfaces__srv__McuConfig_Response *res,
                              const Kv2Config *cfg,
                              bool accepted,
                              uint8_t reject_reason,
                              uint32_t request_id)
{
    res->accepted = accepted;
    res->reject_reason = reject_reason;
    res->request_id = request_id;
    res->config_rev = cfg->revision;
    res->config_generation = cfg->generation;
    res->persisted = cfg->persisted;
    memcpy(res->encoder_ppr, cfg->encoder_ppr, sizeof(res->encoder_ppr));
    memcpy(res->motor_invert, cfg->motor_invert, sizeof(res->motor_invert));
    memcpy(res->pid_kp, cfg->pid_kp, sizeof(res->pid_kp));
    memcpy(res->pid_ki, cfg->pid_ki, sizeof(res->pid_ki));
    memcpy(res->pid_kd, cfg->pid_kd, sizeof(res->pid_kd));
    memcpy(res->pid_ff, cfg->pid_ff, sizeof(res->pid_ff));
    res->max_duty_pct = cfg->max_duty_pct;
    res->max_rpm = cfg->max_rpm;
    res->watchdog_ms = cfg->watchdog_ms;
    res->reversal_deadtime_ms = cfg->reversal_deadtime_ms;
    res->stall_timeout_ms = cfg->stall_timeout_ms;
}

static void on_config_service(const void *req_ptr, void *res_ptr)
{
    const karv2_interfaces__srv__McuConfig_Request *req =
        (const karv2_interfaces__srv__McuConfig_Request *)req_ptr;
    karv2_interfaces__srv__McuConfig_Response *res =
        (karv2_interfaces__srv__McuConfig_Response *)res_ptr;

    if (req->operation == karv2_interfaces__srv__McuConfig_Request__OP_READ) {
        lock_ctrl();
        const Kv2Config snap = g_control.config;
        unlock_ctrl();
        fill_cfg_response(res, &snap, true, karv2_interfaces__srv__McuConfig_Response__REJECT_NONE, req->request_id);
        return;
    }

    lock_ctrl();
    _Static_assert(karv2_interfaces__srv__McuConfig_Request__OP_STAGE_RAM == 1 &&
                   karv2_interfaces__srv__McuConfig_Request__OP_COMMIT_NVS == 2 &&
                   karv2_interfaces__srv__McuConfig_Request__OP_RESET_DEFAULTS == 3,
                   "MCU configuration opcode mismatch");
    if (!kv2_config_is_write(req->operation)) {
        const Kv2Config snap = g_control.config;
        unlock_ctrl();
        fill_cfg_response(res, &snap, false, karv2_interfaces__srv__McuConfig_Response__REJECT_INVALID_RANGE, req->request_id);
        return;
    }
    if (g_config_busy) {
        const Kv2Config snap = g_control.config;
        unlock_ctrl();
        fill_cfg_response(res, &snap, false, karv2_interfaces__srv__McuConfig_Response__REJECT_BUSY, req->request_id);
        return;
    }
    if (!kv2_control_can_update_config(&g_control)) {
        const Kv2Config snap = g_control.config;
        unlock_ctrl();
        fill_cfg_response(res, &snap, false, karv2_interfaces__srv__McuConfig_Response__REJECT_MOTION_ACTIVE, req->request_id);
        return;
    }
    if (req->expected_config_rev != g_control.config.revision) {
        const Kv2Config snap = g_control.config;
        unlock_ctrl();
        fill_cfg_response(res, &snap, false, karv2_interfaces__srv__McuConfig_Response__REJECT_REV_CONFLICT, req->request_id);
        return;
    }

    const Kv2Config previous = g_control.config;
    if (previous.revision == UINT32_MAX ||
        ((req->operation == karv2_interfaces__srv__McuConfig_Request__OP_COMMIT_NVS ||
          req->operation == karv2_interfaces__srv__McuConfig_Request__OP_RESET_DEFAULTS) &&
         previous.generation == UINT32_MAX)) {
        unlock_ctrl();
        fill_cfg_response(res, &previous, false, karv2_interfaces__srv__McuConfig_Response__REJECT_NVS_ERROR, req->request_id);
        return;
    }

    Kv2Config candidate;
    if (req->operation == karv2_interfaces__srv__McuConfig_Request__OP_RESET_DEFAULTS) {
        kv2_config_defaults(&candidate);
        candidate.revision = previous.revision + 1u;
        candidate.generation = previous.generation + 1u;
    } else {
        candidate = previous;
        candidate.revision = previous.revision + 1u;
        memcpy(candidate.encoder_ppr, req->encoder_ppr, sizeof(candidate.encoder_ppr));
        memcpy(candidate.motor_invert, req->motor_invert, sizeof(candidate.motor_invert));
        memcpy(candidate.pid_kp, req->pid_kp, sizeof(candidate.pid_kp));
        memcpy(candidate.pid_ki, req->pid_ki, sizeof(candidate.pid_ki));
        memcpy(candidate.pid_kd, req->pid_kd, sizeof(candidate.pid_kd));
        memcpy(candidate.pid_ff, req->pid_ff, sizeof(candidate.pid_ff));
        candidate.max_duty_pct = req->max_duty_pct;
        candidate.max_rpm = req->max_rpm;
        candidate.watchdog_ms = req->watchdog_ms;
        candidate.reversal_deadtime_ms = req->reversal_deadtime_ms;
        candidate.stall_timeout_ms = req->stall_timeout_ms;
        if (req->operation == karv2_interfaces__srv__McuConfig_Request__OP_COMMIT_NVS) {
            candidate.generation = previous.generation + 1u;
        }
    }

    if (!kv2_config_validate(&candidate)) {
        unlock_ctrl();
        fill_cfg_response(res, &previous, false, karv2_interfaces__srv__McuConfig_Response__REJECT_INVALID_RANGE, req->request_id);
        return;
    }

    const bool do_persist =
        (req->operation == karv2_interfaces__srv__McuConfig_Request__OP_COMMIT_NVS ||
         req->operation == karv2_interfaces__srv__McuConfig_Request__OP_RESET_DEFAULTS);
    g_config_busy = true;
    unlock_ctrl();

    bool persist_ok = true;
    if (do_persist) {
        persist_ok = (kv2_nvs_save(&candidate) == ESP_OK);
        candidate.persisted = persist_ok;
    } else {
        candidate.persisted = false;
    }

    lock_ctrl();
    if (persist_ok) {
        kv2_control_apply_config(&g_control, &candidate);
    }
    const Kv2Config result_cfg = g_control.config;
    g_config_busy = false;
    unlock_ctrl();

    if (!persist_ok) {
        fill_cfg_response(res, &result_cfg, false, karv2_interfaces__srv__McuConfig_Response__REJECT_NVS_ERROR, req->request_id);
        return;
    }
    fill_cfg_response(res, &result_cfg, true, karv2_interfaces__srv__McuConfig_Response__REJECT_NONE, req->request_id);
}

static void on_wheel_test_service(const void *req_ptr, void *res_ptr)
{
    const karv2_interfaces__srv__McuWheelTest_Request *req =
        (const karv2_interfaces__srv__McuWheelTest_Request *)req_ptr;
    karv2_interfaces__srv__McuWheelTest_Response *res =
        (karv2_interfaces__srv__McuWheelTest_Response *)res_ptr;

    lock_ctrl();
    const bool cancelling = req->cancel && g_control.wheel_test.active;
    Kv2WheelTestReject rej;
    if (!req->cancel && (g_config_busy || kv2_motor_hw_read_inhibit() != KV2_INHIBIT_RELEASED_RUN)) {
        rej = KV2_TEST_REJECT_MOTOR_HW_NOT_READY;
    } else if (!req->cancel && req->keepalive_seq != 0) {
        rej = kv2_control_test_keepalive(&g_control, req->session_id, req->keepalive_seq, now_ms())
                  ? KV2_TEST_REJECT_NONE : KV2_TEST_REJECT_INVALID_ARGS;
    } else {
        rej = kv2_control_wheel_test(
            &g_control,
            req->wheel_mask,
            req->mode,
            req->duty_pct,
            req->target_rpm,
            req->duration_ms,
            req->session_id,
            req->cancel,
            now_ms());
    }
    if (cancelling && !disable_locked()) {
        rej = KV2_TEST_REJECT_MOTOR_HW_NOT_READY;
    }
    res->accepted = (rej == KV2_TEST_REJECT_NONE);
    res->reject_reason = (uint8_t)rej;
    res->state = (uint8_t)g_control.state;
    res->request_id = req->request_id;
    unlock_ctrl();
}

static void populate_telemetry_messages(const Kv2SensorSnapshot *sens)
{
    const uint64_t t_us = now_us();
    const uint64_t t_ms = t_us / 1000ULL;
    const uint8_t inhibit = kv2_motor_hw_read_inhibit();

    lock_ctrl();
    const uint64_t cmd_age = (g_control.last_cmd_ms > 0u && t_ms >= g_control.last_cmd_ms)
                                 ? (t_ms - g_control.last_cmd_ms)
                                 : 0u;
    const uint16_t cmd_age_u16 = (cmd_age > UINT16_MAX) ? UINT16_MAX : (uint16_t)cmd_age;

    s_wheel_state_msg.mcu_stamp_us = sens->stamp_us > 0u ? sens->stamp_us : t_us;
    s_wheel_state_msg.boot_id = g_boot_id;
    s_wheel_state_msg.sample_seq = sens->sample_seq;
    s_wheel_state_msg.last_cmd_seq = g_control.last_seq;
    s_wheel_state_msg.session_id = g_control.session_id;
    s_wheel_state_msg.config_rev = g_control.config.revision;
    s_wheel_state_msg.state = (uint8_t)g_control.state;
    s_wheel_state_msg.owner_id = g_control.owner_id;
    s_wheel_state_msg.fault_flags = g_control.fault_flags;
    s_wheel_state_msg.cmd_age_ms = cmd_age_u16;
    s_wheel_state_msg.physical_inhibit = inhibit;

    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        s_wheel_state_msg.encoder_valid[i] = sens->encoder_valid[i] ? 1u : 0u;
        s_wheel_state_msg.encoder_count[i] = sens->encoder_count[i];
        s_wheel_state_msg.dir_estimate[i] = (uint8_t)g_control.rpm_outputs[i].dir_estimate;
        s_wheel_state_msg.rpm_valid[i] = g_control.rpm_outputs[i].rpm_valid ? 1u : 0u;
        s_wheel_state_msg.pulse_hz[i] = g_control.rpm_outputs[i].pulse_hz;
        s_wheel_state_msg.measured_rpm[i] = g_control.rpm_outputs[i].measured_rpm;
        s_wheel_state_msg.target_rpm[i] = g_control.target_rpm[i];
        s_wheel_state_msg.requested_duty_pct[i] = g_control.requested_duty_pct[i];
        s_wheel_state_msg.applied_duty_pct[i] = g_control.applied_duty_pct[i];
    }

    s_status_msg.mcu_stamp_us = t_us;
    s_status_msg.boot_id = g_boot_id;
    s_status_msg.config_rev = g_control.config.revision;
    s_status_msg.config_generation = g_control.config.generation;
    s_status_msg.config_persisted = g_control.config.persisted;
    s_status_msg.ppr_calibrated = kv2_config_all_ppr_calibrated(&g_control.config);
    s_status_msg.motor_output_ready = g_control.motor_output_ready;
    s_status_msg.encoders_ready = sens->encoders_initialized;
    s_status_msg.imu_ready = sens->imu_initialized;
    s_status_msg.imu_identity = sens->imu_identity;
    s_status_msg.imu_address = sens->imu_address;
    s_status_msg.state = (uint8_t)g_control.state;
    s_status_msg.owner_id = g_control.owner_id;
    s_status_msg.session_id = g_control.session_id;
    s_status_msg.fault_flags = g_control.fault_flags;
    s_status_msg.last_cmd_seq = g_control.last_seq;
    s_status_msg.last_cmd_age_ms = cmd_age_u16;
    s_status_msg.watchdog_ms = g_control.config.watchdog_ms;
    s_status_msg.reversal_deadtime_ms = g_control.config.reversal_deadtime_ms;
    s_status_msg.max_duty_pct = g_control.config.max_duty_pct;
    s_status_msg.max_rpm = g_control.config.max_rpm;
    s_status_msg.physical_inhibit = inhibit;
    s_status_msg.encoder_error_count = sens->encoder_error_count;
    s_status_msg.imu_error_count = sens->imu_error_count;
    s_status_msg.wheel_test_active = g_control.wheel_test.active;
    s_status_msg.wheel_test_mask = g_control.wheel_test.wheel_mask;
    s_status_msg.wheel_test_last_result = g_control.wheel_test.last_result;
    s_status_msg.uptime_ms = (uint32_t)t_ms;
    unlock_ctrl();

    s_imu_msg.mcu_stamp_us = sens->stamp_us > 0u ? sens->stamp_us : t_us;
    s_imu_msg.boot_id = g_boot_id;
    s_imu_msg.sample_seq = sens->sample_seq;
    s_imu_msg.imu_identity = sens->imu_identity;
    s_imu_msg.valid = sens->imu_valid;
    for (int i = 0; i < 3; ++i) {
        s_imu_msg.accel_raw[i] = sens->accel_raw[i];
        s_imu_msg.gyro_raw[i] = sens->gyro_raw[i];
        s_imu_msg.accel_m_s2[i] = sens->accel_m_s2[i];
        s_imu_msg.gyro_rad_s[i] = sens->gyro_rad_s[i];
    }
    s_imu_msg.temp_raw = sens->temp_raw;
    s_imu_msg.temperature_c = sens->temperature_c;
}

static void init_static_msgs(void)
{
    karv2_interfaces__msg__WheelCommand__init(&s_cmd_msg);
    karv2_interfaces__msg__WheelState__init(&s_wheel_state_msg);
    karv2_interfaces__msg__McuStatus__init(&s_status_msg);
    karv2_interfaces__msg__ImuRaw__init(&s_imu_msg);
    karv2_interfaces__srv__McuArm_Request__init(&s_arm_req);
    karv2_interfaces__srv__McuArm_Response__init(&s_arm_res);
    karv2_interfaces__srv__McuStop_Request__init(&s_stop_req);
    karv2_interfaces__srv__McuStop_Response__init(&s_stop_res);
    karv2_interfaces__srv__McuConfig_Request__init(&s_cfg_req);
    karv2_interfaces__srv__McuConfig_Response__init(&s_cfg_res);
    karv2_interfaces__srv__McuWheelTest_Request__init(&s_test_req);
    karv2_interfaces__srv__McuWheelTest_Response__init(&s_test_res);
}

typedef struct {
    rcl_allocator_t allocator;
    rclc_support_t support;
    rcl_node_t node;
    rcl_publisher_t pub_wheel_state;
    rcl_publisher_t pub_imu;
    rcl_publisher_t pub_status;
#ifdef KV2_RANGES
    rcl_publisher_t pub_range;
#endif
    rcl_subscription_t sub_cmd;
    rcl_service_t srv_arm;
    rcl_service_t srv_stop;
    rcl_service_t srv_config;
    rcl_service_t srv_wheel_test;
    rclc_executor_t executor;
    bool initialized;
} UrosEntities;

static void destroy_uros_entities(UrosEntities *e)
{
    if (!e->initialized) {
        return;
    }
    rcl_ret_t rc = RCL_RET_OK;
    rc = rclc_executor_fini(&e->executor);
    rc = rcl_service_fini(&e->srv_wheel_test, &e->node);
    rc = rcl_service_fini(&e->srv_config, &e->node);
    rc = rcl_service_fini(&e->srv_stop, &e->node);
    rc = rcl_service_fini(&e->srv_arm, &e->node);
    rc = rcl_subscription_fini(&e->sub_cmd, &e->node);
#ifdef KV2_RANGES
    rc = rcl_publisher_fini(&e->pub_range, &e->node);
#endif
    rc = rcl_publisher_fini(&e->pub_status, &e->node);
    rc = rcl_publisher_fini(&e->pub_imu, &e->node);
    rc = rcl_publisher_fini(&e->pub_wheel_state, &e->node);
    rc = rcl_node_fini(&e->node);
    rc = rclc_support_fini(&e->support);
    (void)rc;
    memset(e, 0, sizeof(*e));
}

static bool create_uros_entities(UrosEntities *e)
{
    memset(e, 0, sizeof(*e));
    e->node = rcl_get_zero_initialized_node();
    e->pub_wheel_state = rcl_get_zero_initialized_publisher();
    e->pub_imu = rcl_get_zero_initialized_publisher();
    e->pub_status = rcl_get_zero_initialized_publisher();
#ifdef KV2_RANGES
    e->pub_range = rcl_get_zero_initialized_publisher();
#endif
    e->sub_cmd = rcl_get_zero_initialized_subscription();
    e->srv_arm = rcl_get_zero_initialized_service();
    e->srv_stop = rcl_get_zero_initialized_service();
    e->srv_config = rcl_get_zero_initialized_service();
    e->srv_wheel_test = rcl_get_zero_initialized_service();
    e->executor = rclc_executor_get_zero_initialized_executor();
    e->allocator = rcl_get_default_allocator();
    if (rclc_support_init(&e->support, 0, NULL, &e->allocator) != RCL_RET_OK) {
        return false;
    }
    e->initialized = true;
    if (rclc_node_init_default(&e->node, "karv2_mcu", "", &e->support) != RCL_RET_OK) {
        destroy_uros_entities(e);
        return false;
    }

    bool ok = true;
    ok = ok && (rclc_publisher_init_best_effort(
                    &e->pub_wheel_state, &e->node,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(karv2_interfaces, msg, WheelState),
                    "/karv2/mcu/wheel_state") == RCL_RET_OK);
    ok = ok && (rclc_publisher_init_best_effort(
                    &e->pub_imu, &e->node,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(karv2_interfaces, msg, ImuRaw),
                    "/karv2/mcu/imu") == RCL_RET_OK);
    ok = ok && (rclc_publisher_init_default(
                    &e->pub_status, &e->node,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(karv2_interfaces, msg, McuStatus),
                    "/karv2/mcu/status") == RCL_RET_OK);
#ifdef KV2_RANGES
    ok = ok && (rclc_publisher_init_best_effort(
                    &e->pub_range, &e->node,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(karv2_interfaces, msg, RangeSample),
                    "/karv2/mcu/range") == RCL_RET_OK);
#endif
    ok = ok && (rclc_subscription_init_default(
                    &e->sub_cmd, &e->node,
                    ROSIDL_GET_MSG_TYPE_SUPPORT(karv2_interfaces, msg, WheelCommand),
                    "/karv2/mcu/wheel_command") == RCL_RET_OK);
    ok = ok && (rclc_service_init_default(
                    &e->srv_arm, &e->node,
                    ROSIDL_GET_SRV_TYPE_SUPPORT(karv2_interfaces, srv, McuArm),
                    "/karv2/mcu/arm") == RCL_RET_OK);
    ok = ok && (rclc_service_init_default(
                    &e->srv_stop, &e->node,
                    ROSIDL_GET_SRV_TYPE_SUPPORT(karv2_interfaces, srv, McuStop),
                    "/karv2/mcu/stop") == RCL_RET_OK);
    ok = ok && (rclc_service_init_default(
                    &e->srv_config, &e->node,
                    ROSIDL_GET_SRV_TYPE_SUPPORT(karv2_interfaces, srv, McuConfig),
                    "/karv2/mcu/config") == RCL_RET_OK);
    ok = ok && (rclc_service_init_default(
                    &e->srv_wheel_test, &e->node,
                    ROSIDL_GET_SRV_TYPE_SUPPORT(karv2_interfaces, srv, McuWheelTest),
                    "/karv2/mcu/wheel_test") == RCL_RET_OK);
    ok = ok && (rclc_executor_init(&e->executor, &e->support.context, 5, &e->allocator) == RCL_RET_OK);
    ok = ok && (rclc_executor_add_subscription(
                    &e->executor, &e->sub_cmd, &s_cmd_msg, &on_wheel_command, ON_NEW_DATA) == RCL_RET_OK);
    ok = ok && (rclc_executor_add_service(
                    &e->executor, &e->srv_arm, &s_arm_req, &s_arm_res, &on_arm_service) == RCL_RET_OK);
    ok = ok && (rclc_executor_add_service(
                    &e->executor, &e->srv_stop, &s_stop_req, &s_stop_res, &on_stop_service) == RCL_RET_OK);
    ok = ok && (rclc_executor_add_service(
                    &e->executor, &e->srv_config, &s_cfg_req, &s_cfg_res, &on_config_service) == RCL_RET_OK);
    ok = ok && (rclc_executor_add_service(
                    &e->executor, &e->srv_wheel_test, &s_test_req, &s_test_res, &on_wheel_test_service) == RCL_RET_OK);

    e->initialized = true;
    if (!ok) {
        destroy_uros_entities(e);
        return false;
    }
    (void)rmw_uros_sync_session(500);
    return true;
}

static void uros_task(void *arg)
{
    (void)arg;
    UrosAgentState state = UROS_WAITING_AGENT;
    UrosEntities entities;
    memset(&entities, 0, sizeof(entities));

    uint64_t last_wheel_pub_ms = 0;
    uint64_t next_imu_ms = 0;
    uint64_t last_status_pub_ms = 0;
    uint64_t last_ping_ms = 0;
    uint32_t last_imu_seq = 0;
    uint32_t missed = 0;
    uint32_t pub_fail_streak = 0;

    for (;;) {
        const uint64_t t_ms = now_ms();
        switch (state) {
        case UROS_WAITING_AGENT:
            if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
                state = UROS_AGENT_AVAILABLE;
            } else {
                vTaskDelay(pdMS_TO_TICKS(200));
            }
            break;

        case UROS_AGENT_AVAILABLE:
            if (create_uros_entities(&entities)) {
                last_wheel_pub_ms = t_ms;
                next_imu_ms = now_ms() + CONFIG_KARV2_IMU_PERIOD_MS;
                last_status_pub_ms = t_ms;
                last_ping_ms = t_ms;
                pub_fail_streak = 0;
                state = UROS_AGENT_CONNECTED;
            } else {
                lock_ctrl();
                kv2_control_on_agent_lost(&g_control, now_ms());
                unlock_ctrl();
                state = UROS_WAITING_AGENT;
                vTaskDelay(pdMS_TO_TICKS(300));
            }
            break;

        case UROS_AGENT_CONNECTED: {
            (void)rclc_executor_spin_some(&entities.executor, RCL_MS_TO_NS(5));

            Kv2SensorSnapshot sens;
            if (!kv2_sensors_get_snapshot(&g_sensors, &sens)) {
                memset(&sens, 0, sizeof(sens));
            }
            populate_telemetry_messages(&sens);

            if (t_ms - last_wheel_pub_ms >= CONFIG_KARV2_WHEEL_STATE_PERIOD_MS) {
                last_wheel_pub_ms = t_ms;
                if (rcl_publish(&entities.pub_wheel_state, &s_wheel_state_msg, NULL) != RCL_RET_OK) {
                    s_status_msg.wheel_publish_errors++;
                    pub_fail_streak++;
                } else {
                    pub_fail_streak = 0;
                }
            }
            if (kv2_due(now_ms(), &next_imu_ms, CONFIG_KARV2_IMU_PERIOD_MS, &missed)) {
                s_status_msg.imu_missed_slots = missed;
                if (!sens.stamp_us || sens.sample_seq == last_imu_seq) {
                    s_status_msg.imu_no_sample++;
                } else {
                    last_imu_seq = sens.sample_seq;
                    s_imu_msg.publish_stamp_us = now_us();
                    if (rcl_publish(&entities.pub_imu, &s_imu_msg, NULL) != RCL_RET_OK) {
                        s_status_msg.imu_publish_errors++;
                        pub_fail_streak++;
                    } else {
                        pub_fail_streak = 0;
                    }
                }
            }
            if (t_ms - last_status_pub_ms >= CONFIG_KARV2_STATUS_PERIOD_MS) {
                last_status_pub_ms = t_ms;
                if (rcl_publish(&entities.pub_status, &s_status_msg, NULL) != RCL_RET_OK) {
                    s_status_msg.status_publish_errors++;
                    pub_fail_streak++;
                } else {
                    pub_fail_streak = 0;
                }
            }

#ifdef KV2_RANGES
            karv2_interfaces__msg__RangeSample sample = {.boot_id = g_boot_id};
            if (kv2_range_take(&sample.sensor, &sample.mcu_stamp_us, &sample.distance_mm) &&
                now_us() - sample.mcu_stamp_us < 200000 &&
                rcl_publish(&entities.pub_range, &sample, NULL) != RCL_RET_OK) {
                pub_fail_streak++;
            }
#endif
            if (pub_fail_streak >= 8u || (t_ms - last_ping_ms >= 1000u)) {
                last_ping_ms = t_ms;
                if (rmw_uros_ping_agent(40, 1) != RMW_RET_OK) {
                    state = UROS_AGENT_DISCONNECTED;
                    break;
                }
                pub_fail_streak = 0;
            }
            vTaskDelay(pdMS_TO_TICKS(5));
            break;
        }

        case UROS_AGENT_DISCONNECTED:
        default:
            lock_ctrl();
            kv2_control_on_agent_lost(&g_control, now_ms());
            (void)disable_locked();
            unlock_ctrl();
            destroy_uros_entities(&entities);
            state = UROS_WAITING_AGENT;
            vTaskDelay(pdMS_TO_TICKS(250));
            break;
        }
    }
}

void app_main(void)
{
    /* 1. Safe boot: force EN and all 8 H-bridge PWM outputs LOW before anything else. */
    kv2_motor_hw_safe_boot();

    /* 2. Suppress ESP-IDF UART0 logs so binary XRCE-DDS frames stay clean. */
    esp_log_level_set("*", ESP_LOG_NONE);

    init_static_msgs();

    g_boot_id = (((uint64_t)esp_random()) << 32) | (uint64_t)esp_random();
    if (g_boot_id == 0u) {
        g_boot_id = 1u;
    }

    g_ctrl_mutex = xSemaphoreCreateMutex();
    if (g_ctrl_mutex == NULL) {
        kv2_motor_hw_safe_boot();
        return;
    }

    Kv2Config initial_cfg;
    kv2_config_defaults(&initial_cfg);
    (void)kv2_nvs_init();
    (void)kv2_nvs_load(&initial_cfg);

    const bool motor_hw_ok = (kv2_motor_hw_init() == ESP_OK);
    kv2_control_init(&g_control, &initial_cfg, motor_hw_ok);

    if (kv2_sensors_init(&g_sensors) != ESP_OK) {
        /* Record unavailable hardware in control core; motor safety remains independent. */
        lock_ctrl();
        if (!g_sensors.encoders_initialized) {
            g_control.fault_flags |= KV2_FAULT_ENCODER_HW;
        }
        if (!g_sensors.imu_initialized) {
            g_control.fault_flags |= KV2_FAULT_IMU_HW;
        }
        unlock_ctrl();
    }
    if (kv2_sensors_start(&g_sensors) != ESP_OK) {
        kv2_control_latch_fault(&g_control, KV2_FAULT_ENCODER_HW | KV2_FAULT_IMU_HW, now_ms());
    }

    if (xTaskCreate(motor_task, "kv2_motor", 4096, NULL, 8, NULL) != pdPASS) {
        lock_ctrl();
        g_control.motor_output_ready = false;
        kv2_control_latch_fault(&g_control, KV2_FAULT_PWM_INIT, now_ms());
        unlock_ctrl();
        (void)kv2_motor_hw_force_zero();
    }

#ifdef KV2_RANGES
    kv2_ranges_start(g_sensors.i2c_bus);
#endif
    const rmw_ret_t transport_rc = rmw_uros_set_custom_transport(
        true,
        (void *)&g_uart_port,
        kv2_serial_open,
        kv2_serial_close,
        kv2_serial_write,
        kv2_serial_read);

    if (transport_rc != RMW_RET_OK) {
        lock_ctrl();
        kv2_control_on_agent_lost(&g_control, now_ms());
        unlock_ctrl();
        (void)kv2_motor_hw_force_zero();
        return;
    }

    if (xTaskCreate(
        uros_task,
        "kv2_uros",
        CONFIG_MICRO_ROS_APP_STACK,
        NULL,
        CONFIG_MICRO_ROS_APP_TASK_PRIO,
        NULL) != pdPASS) {
        /* Do not silently run a motor-control task without its host watchdog. */
        lock_ctrl();
        kv2_control_on_agent_lost(&g_control, now_ms());
        unlock_ctrl();
        (void)kv2_motor_hw_force_zero();
    }
}
