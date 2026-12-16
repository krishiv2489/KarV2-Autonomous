#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float integral;
    float prev_meas;
    float d_filtered;
    bool has_prev_meas;
} Kv2WheelPidState;

typedef struct {
    float kp;
    float ki;
    float kd;
    float ff;
    int16_t max_duty_pct;
} Kv2PidParams;

void kv2_pid_reset(Kv2WheelPidState *state);
int16_t kv2_pid_step(
    Kv2WheelPidState *state,
    const Kv2PidParams *params,
    float target_rpm,
    float measured_rpm,
    bool meas_valid,
    float dt_s
);

#ifdef __cplusplus
}
#endif
