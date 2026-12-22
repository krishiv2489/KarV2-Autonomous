#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KV2_RPM_EVENT_CAP 16
#define KV2_RPM_ZERO_TIMEOUT_US 250000ULL
#define KV2_RPM_WINDOW_US 120000ULL

typedef enum {
    KV2_DIR_UNKNOWN = 0,
    KV2_DIR_FORWARD = 1,
    KV2_DIR_REVERSE = 2,
    KV2_DIR_ZERO = 3,
} Kv2DirEstimate;

typedef struct {
    uint64_t stamp_us;
    int64_t count;
} Kv2PulseEvent;

typedef struct {
    bool initialized;
    int64_t last_count;
    uint64_t last_sample_us;
    uint64_t last_pulse_us;
    /* Number of timestamped encoder-bearing samples observed since the last
     * clean anchor.  The initial sample is a baseline, not a pulse event. */
    uint8_t pulse_event_count;
    Kv2PulseEvent events[KV2_RPM_EVENT_CAP];
    uint8_t event_head;
    uint8_t event_len;
} Kv2WheelRpmTracker;

typedef struct {
    float pulse_hz;
    float measured_rpm;
    bool rpm_valid;
    Kv2DirEstimate dir_estimate;
} Kv2RpmOutput;

void kv2_rpm_tracker_reset(Kv2WheelRpmTracker *tracker);
Kv2RpmOutput kv2_rpm_tracker_update_with_timeout(
    Kv2WheelRpmTracker *tracker,
    int64_t count,
    uint64_t stamp_us,
    bool encoder_valid,
    float ppr,
    int16_t applied_duty_pct,
    bool reversing_deadtime,
    uint64_t zero_timeout_us
);
Kv2RpmOutput kv2_rpm_tracker_update(
    Kv2WheelRpmTracker *tracker,
    int64_t count,
    uint64_t stamp_us,
    bool encoder_valid,
    float ppr,
    int16_t applied_duty_pct,
    bool reversing_deadtime
);

#ifdef __cplusplus
}
#endif
