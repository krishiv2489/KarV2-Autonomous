#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "karv2/hw_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

#define KV2_CONFIG_MAGIC 0x4B563241u /* "KV2A" */
#define KV2_CONFIG_SCHEMA_VERSION 1u
#define KV2_CONFIG_PPR_MAX 100000.0f

typedef struct {
    uint32_t revision;
    uint32_t generation;
    bool persisted;
    float encoder_ppr[KV2_WHEEL_COUNT];
    uint8_t motor_invert[KV2_WHEEL_COUNT];
    float pid_kp[KV2_WHEEL_COUNT];
    float pid_ki[KV2_WHEEL_COUNT];
    float pid_kd[KV2_WHEEL_COUNT];
    float pid_ff[KV2_WHEEL_COUNT];
    int16_t max_duty_pct;
    float max_rpm;
    uint16_t watchdog_ms;
    uint16_t reversal_deadtime_ms;
    uint32_t stall_timeout_ms;
} Kv2Config;

typedef struct {
    uint32_t magic;
    uint16_t schema_version;
    uint16_t struct_size;
    uint32_t revision;
    uint32_t generation;
    float encoder_ppr[KV2_WHEEL_COUNT];
    uint8_t motor_invert[KV2_WHEEL_COUNT];
    uint8_t reserved[4];
    float pid_kp[KV2_WHEEL_COUNT];
    float pid_ki[KV2_WHEEL_COUNT];
    float pid_kd[KV2_WHEEL_COUNT];
    float pid_ff[KV2_WHEEL_COUNT];
    int16_t max_duty_pct;
    uint16_t watchdog_ms;
    uint16_t reversal_deadtime_ms;
    uint16_t reserved_v1; /* Preserve v1 offsets and CRC coverage. */
    float max_rpm;
    uint32_t stall_timeout_ms;
    uint32_t crc32;
} Kv2ConfigBlob;

bool kv2_ground_profile_matches(const Kv2Config *cfg);
void kv2_config_defaults(Kv2Config *cfg);
/* Wire values checked against generated McuConfig constants in main.c. */
static inline bool kv2_config_is_write(uint8_t operation)
{
    return operation == 1u || operation == 2u || operation == 3u;
}

bool kv2_config_validate(const Kv2Config *cfg);
bool kv2_config_all_ppr_calibrated(const Kv2Config *cfg);
uint32_t kv2_crc32(const void *data, size_t len);
void kv2_config_to_blob(const Kv2Config *cfg, Kv2ConfigBlob *blob);
bool kv2_config_from_blob(const Kv2ConfigBlob *blob, Kv2Config *cfg);

#ifdef __cplusplus
}
#endif
