#include "karv2/pid_controller.h"

#include <math.h>
#include <string.h>

void kv2_pid_reset(Kv2WheelPidState *state)
{
    if (state != NULL) {
        memset(state, 0, sizeof(*state));
    }
}

int16_t kv2_pid_step(
    Kv2WheelPidState *state,
    const Kv2PidParams *params,
    float target_rpm,
    float measured_rpm,
    bool meas_valid,
    float dt_s
)
{
    if (state == NULL || params == NULL || !isfinite(target_rpm) || !isfinite(dt_s) || dt_s <= 0.0f) {
        return 0;
    }
    if (fabsf(target_rpm) < 1e-3f) {
        kv2_pid_reset(state);
        return 0;
    }
    const float max_duty = (float)(params->max_duty_pct > 0 ? params->max_duty_pct : 0);
    if (max_duty <= 0.0f) {
        kv2_pid_reset(state);
        return 0;
    }

    const float meas = (meas_valid && isfinite(measured_rpm)) ? measured_rpm : 0.0f;
    const float err = target_rpm - meas;

    float deriv = 0.0f;
    if (meas_valid && isfinite(measured_rpm)) {
        if (state->has_prev_meas) {
            const float raw_d = -(meas - state->prev_meas) / dt_s;
            /* Low-pass filter derivative (alpha ~ 0.3 at 100 Hz) */
            state->d_filtered = 0.7f * state->d_filtered + 0.3f * raw_d;
            deriv = state->d_filtered;
        }
        state->prev_meas = meas;
        state->has_prev_meas = true;
    }

    const float ff_term = params->ff * target_rpm;
    const float p_term = params->kp * err;
    const float d_term = params->kd * deriv;
    const float pre_clamp = ff_term + p_term + state->integral + d_term;

    /* Conditional anti-windup: freeze integral when saturated in same direction as error. */
    const bool sat_high = (pre_clamp >= max_duty) && (err > 0.0f);
    const bool sat_low = (pre_clamp <= -max_duty) && (err < 0.0f);
    if (!sat_high && !sat_low && params->ki > 0.0f) {
        state->integral += params->ki * err * dt_s;
        if (state->integral > max_duty) {
            state->integral = max_duty;
        } else if (state->integral < -max_duty) {
            state->integral = -max_duty;
        }
    }

    float out = ff_term + p_term + state->integral + d_term;
    if (out > max_duty) {
        out = max_duty;
    } else if (out < -max_duty) {
        out = -max_duty;
    }
    /* Never allow PID noise to invert requested target sign before explicit reversal deadtime. */
    if (target_rpm > 0.0f && out < 0.0f) {
        out = 0.0f;
    } else if (target_rpm < 0.0f && out > 0.0f) {
        out = 0.0f;
    }
    return (int16_t)lroundf(out);
}
