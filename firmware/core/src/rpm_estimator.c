#include "karv2/rpm_estimator.h"

#include <math.h>
#include <string.h>

void kv2_rpm_tracker_reset(Kv2WheelRpmTracker *tracker)
{
    if (tracker != NULL) {
        memset(tracker, 0, sizeof(*tracker));
    }
}

static void push_event(Kv2WheelRpmTracker *tracker, uint64_t stamp_us, int64_t count)
{
    uint8_t idx;
    if (tracker->event_len < KV2_RPM_EVENT_CAP) {
        idx = (uint8_t)((tracker->event_head + tracker->event_len) % KV2_RPM_EVENT_CAP);
        tracker->event_len++;
    } else {
        idx = tracker->event_head;
        tracker->event_head = (uint8_t)((tracker->event_head + 1u) % KV2_RPM_EVENT_CAP);
    }
    tracker->events[idx].stamp_us = stamp_us;
    tracker->events[idx].count = count;
}

static const Kv2PulseEvent *event_at(const Kv2WheelRpmTracker *tracker, uint8_t offset)
{
    return &tracker->events[(tracker->event_head + offset) % KV2_RPM_EVENT_CAP];
}

Kv2RpmOutput kv2_rpm_tracker_update(
    Kv2WheelRpmTracker *tracker,
    int64_t count,
    uint64_t stamp_us,
    bool encoder_valid,
    float ppr,
    int16_t applied_duty_pct,
    bool reversing_deadtime
)
{
    Kv2RpmOutput out = {
        .pulse_hz = 0.0f,
        .measured_rpm = NAN,
        .rpm_valid = false,
        .dir_estimate = KV2_DIR_UNKNOWN,
    };
    if (tracker == NULL || !encoder_valid) {
        if (tracker != NULL) {
            kv2_rpm_tracker_reset(tracker);
        }
        return out;
    }

    if (!tracker->initialized || stamp_us < tracker->last_sample_us || count < tracker->last_count) {
        /* First sample, time jump backwards, or counter reset: anchor cleanly without fabricating speed. */
        kv2_rpm_tracker_reset(tracker);
        tracker->initialized = true;
        tracker->last_count = count;
        tracker->last_sample_us = stamp_us;
        tracker->last_pulse_us = stamp_us;
        push_event(tracker, stamp_us, count);
        out.dir_estimate = (applied_duty_pct == 0 && !reversing_deadtime) ? KV2_DIR_ZERO : KV2_DIR_UNKNOWN;
        return out;
    }

    const int64_t delta = count - tracker->last_count;
    if (stamp_us == tracker->last_sample_us) {
        /* Repeated snapshot timestamp (e.g. motor_task ran before sensor_task updated):
         * preserve pulse window without wiping history or resetting rpm_valid. */
        if (delta > 0) {
            tracker->last_count = count;
            tracker->last_pulse_us = stamp_us;
        }
    } else {
        tracker->last_count = count;
        tracker->last_sample_us = stamp_us;
        if (delta > 0) {
            tracker->last_pulse_us = stamp_us;
            push_event(tracker, stamp_us, count);
        }
    }

    if (stamp_us - tracker->last_pulse_us > KV2_RPM_ZERO_TIMEOUT_US) {
        out.pulse_hz = 0.0f;
        /* Keep only the current resting anchor so next motion starts cleanly. */
        tracker->event_head = 0;
        tracker->event_len = 1;
        tracker->events[0].stamp_us = stamp_us;
        tracker->events[0].count = count;
    } else if (tracker->event_len >= 2u) {
        const Kv2PulseEvent *newest = event_at(tracker, (uint8_t)(tracker->event_len - 1u));
        const Kv2PulseEvent *anchor = event_at(tracker, 0);
        for (uint8_t i = 0; i + 1u < tracker->event_len; ++i) {
            const Kv2PulseEvent *cand = event_at(tracker, i);
            if (newest->stamp_us - cand->stamp_us <= KV2_RPM_WINDOW_US) {
                anchor = cand;
                break;
            }
        }
        /* Ensure anchor != newest if newest is far from older events (sparse pulses). */
        if (anchor == newest && tracker->event_len >= 2u) {
            anchor = event_at(tracker, (uint8_t)(tracker->event_len - 2u));
        }
        const uint64_t dt_us = newest->stamp_us - anchor->stamp_us;
        const int64_t dc = newest->count - anchor->count;
        if (dt_us > 0u && dc > 0) {
            const double dt_s = (double)dt_us / 1000000.0;
            const double hz = (double)dc / dt_s;
            if (isfinite(hz) && hz >= 0.0) {
                out.pulse_hz = (float)hz;
            }
        }
    }

    /* Direction estimation: single-channel optical encoder cannot verify direction during coasting. */
    if (reversing_deadtime) {
        out.dir_estimate = (delta == 0 && out.pulse_hz == 0.0f) ? KV2_DIR_ZERO : KV2_DIR_UNKNOWN;
    } else if (applied_duty_pct > 0) {
        out.dir_estimate = KV2_DIR_FORWARD;
    } else if (applied_duty_pct < 0) {
        out.dir_estimate = KV2_DIR_REVERSE;
    } else {
        /* Applied duty is zero: stationary is DIR_ZERO, moving pulses are DIR_UNKNOWN (coasting/external). */
        out.dir_estimate = (delta == 0 && out.pulse_hz == 0.0f) ? KV2_DIR_ZERO : KV2_DIR_UNKNOWN;
    }

    if (isfinite(ppr) && ppr >= 1.0f) {
        const float rpm_mag = 60.0f * out.pulse_hz / ppr;
        if (out.dir_estimate == KV2_DIR_ZERO) {
            out.measured_rpm = 0.0f;
            out.rpm_valid = true;
        } else if (out.dir_estimate == KV2_DIR_FORWARD) {
            out.measured_rpm = rpm_mag;
            out.rpm_valid = true;
        } else if (out.dir_estimate == KV2_DIR_REVERSE) {
            out.measured_rpm = -rpm_mag;
            out.rpm_valid = true;
        } else {
            out.measured_rpm = NAN;
            out.rpm_valid = false;
        }
    }

    return out;
}
