#pragma once

#include <stdint.h>

#define KV2_WHEEL_COUNT 4
#define KV2_WHEEL_FL 0
#define KV2_WHEEL_FR 1
#define KV2_WHEEL_RL 2
#define KV2_WHEEL_RR 3

/* Verified KarV2 GPIO contract (preserve from tested M1 baseline). */
#define KV2_ENABLE_GPIO 23
#define KV2_RPWM_FL_GPIO 25
#define KV2_LPWM_FL_GPIO 26
#define KV2_RPWM_FR_GPIO 27
#define KV2_LPWM_FR_GPIO 14
#define KV2_RPWM_RL_GPIO 16
#define KV2_LPWM_RL_GPIO 17
#define KV2_RPWM_RR_GPIO 18
#define KV2_LPWM_RR_GPIO 19

#define KV2_ENC_FL_GPIO 34
#define KV2_ENC_FR_GPIO 35
#define KV2_ENC_RL_GPIO 36
#define KV2_ENC_RR_GPIO 39

#define KV2_I2C_SDA_GPIO 21
#define KV2_I2C_SCL_GPIO 22

/* Optional physical inhibit feedback GPIO (unconfigured unless hardware verified). */
#define KV2_INHIBIT_FEEDBACK_GPIO 4

/* Reserved GPIOs - do not reuse without electrical review. */
#define KV2_RESERVED_SERVO_GPIO 13
#define KV2_RESERVED_ADC1_GPIO 32
#define KV2_RESERVED_ADC2_GPIO 33

/* PWM & timing baseline. */
#define KV2_PWM_HZ 20000
#define KV2_PWM_RESOLUTION_BITS 10
#define KV2_LEDC_MAX_DUTY ((1U << KV2_PWM_RESOLUTION_BITS) - 1U)
#define KV2_PCNT_GLITCH_NS 1000
#define KV2_IMU_I2C_HZ 100000

/* Fixed task periods. */
#define KV2_CONTROL_PERIOD_MS 10
#define KV2_SENSOR_PERIOD_MS 10

/* Hard safety invariant limits (not overridable by config or RPC). */
#define KV2_HARD_MIN_WATCHDOG_MS 50U
#define KV2_HARD_MAX_WATCHDOG_MS 350U
#define KV2_HARD_MIN_REVERSAL_MS 80U
#define KV2_HARD_MAX_REVERSAL_MS 1000U
/* The explicit finite bench wheel-test service may exercise the full PWM
 * range.  Normal config/session command paths remain limited by
 * KV2_HARD_MAX_DUTY_PCT and the persisted operating profile. */
#define KV2_HARD_MAX_DUTY_PCT 80
#define KV2_HARD_MAX_BENCH_TEST_DUTY_PCT 100
#define KV2_HARD_MAX_RPM 150.0f
#define KV2_HARD_MIN_STALL_TIMEOUT_MS 150U
#define KV2_HARD_MAX_STALL_TIMEOUT_MS 5000U
#define KV2_HARD_MIN_TEST_DURATION_MS 50U
#define KV2_HARD_MAX_TEST_DURATION_MS 5000U
#define KV2_HARD_DUTY_SLEW_PCT_PER_TICK 4
#define KV2_HARD_RPM_SLEW_PER_TICK 5.0f
#define KV2_STALL_DUTY_THRESHOLD_PCT 15

/* Measured lifted-wheel breakaway characterization used only by the closed-
 * loop RPM path.  These floors are deliberately below the normal 35% duty
 * profile cap and never raise a requested/session cap.  The three wheels that
 * start at approximately 20% receive a small margin; RR starts at
 * approximately 25% and receives the corresponding margin.  Direct finite
 * bench-duty tests do not use these values. */
#define KV2_RPM_STARTUP_DUTY_FL_PCT 22
#define KV2_RPM_STARTUP_DUTY_FR_PCT 22
#define KV2_RPM_STARTUP_DUTY_RL_PCT 22
#define KV2_RPM_STARTUP_DUTY_RR_PCT 27

/* At 10 RPM and approximately 20 PPR, one encoder pulse takes about 302 ms.
 * Add a bounded startup/phase margin after the measured duty floor, while
 * retaining the configured timeout for normal and faster RPM operation. */
#define KV2_RPM_STALL_STARTUP_GRACE_MS 100U
/* One telemetry period plus a small control-tick phase allowance.  This is
 * applied only while waiting for the initial encoder progress threshold, not
 * to the sustained-running stall timeout. */
#define KV2_RPM_STALL_DEADLINE_MARGIN_MS 50U
