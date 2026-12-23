#include "karv2/config_store.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

uint32_t kv2_crc32(const void *data, size_t len)
{
    const uint8_t *bytes = (const uint8_t *)data;
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < len; ++i) {
        crc ^= bytes[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }
    return ~crc;
}

void kv2_config_defaults(Kv2Config *cfg)
{
    if (cfg == NULL) {
        return;
    }
    memset(cfg, 0, sizeof(*cfg));
    cfg->revision = 1u;
    cfg->generation = 0u;
    cfg->persisted = false;

    static const float ppr[] = KV2_PROFILE_PPR;
    static const float kp[] = KV2_PROFILE_KP, ki[] = KV2_PROFILE_KI;
    static const float kd[] = KV2_PROFILE_KD, ff[] = KV2_PROFILE_FF;
    const uint8_t default_invert[KV2_WHEEL_COUNT] = KV2_PROFILE_MOTOR_INVERT;
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        cfg->encoder_ppr[i] = ppr[i];
        cfg->motor_invert[i] = default_invert[i];
        cfg->pid_kp[i] = kp[i];
        cfg->pid_ki[i] = ki[i];
        cfg->pid_kd[i] = kd[i];
        cfg->pid_ff[i] = ff[i];
    }
    cfg->max_duty_pct = KV2_PROFILE_DUTY_PCT;
    cfg->max_rpm = KV2_PROFILE_MAX_RPM;
    cfg->watchdog_ms = KV2_PROFILE_WATCHDOG_MS;
    cfg->reversal_deadtime_ms = KV2_PROFILE_REVERSAL_MS;
    cfg->stall_timeout_ms = KV2_PROFILE_STALL_MS;
}

bool kv2_config_validate(const Kv2Config *cfg)
{
    if (cfg == NULL || cfg->revision == 0u) {
        return false;
    }
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        const float ppr = cfg->encoder_ppr[i];
        if (!isfinite(ppr) || ppr < 0.0f || ppr > KV2_CONFIG_PPR_MAX) {
            return false;
        }
        if (ppr > 0.0f && ppr < 1.0f) {
            return false;
        }
        if (cfg->motor_invert[i] > 1u) {
            return false;
        }
        if (!isfinite(cfg->pid_kp[i]) || cfg->pid_kp[i] < 0.0f || cfg->pid_kp[i] > 10.0f) {
            return false;
        }
        if (!isfinite(cfg->pid_ki[i]) || cfg->pid_ki[i] < 0.0f || cfg->pid_ki[i] > 20.0f) {
            return false;
        }
        if (!isfinite(cfg->pid_kd[i]) || cfg->pid_kd[i] < 0.0f || cfg->pid_kd[i] > 2.0f) {
            return false;
        }
        if (!isfinite(cfg->pid_ff[i]) || cfg->pid_ff[i] < 0.0f || cfg->pid_ff[i] > 5.0f) {
            return false;
        }
    }
    /* Legacy NVS and runtime settings cannot relax the reviewed profile. */
    if (cfg->max_duty_pct > KV2_PROFILE_DUTY_PCT || cfg->max_rpm > KV2_PROFILE_MAX_RPM ||
        cfg->watchdog_ms > KV2_PROFILE_WATCHDOG_MS ||
        cfg->reversal_deadtime_ms < KV2_PROFILE_REVERSAL_MS ||
        cfg->stall_timeout_ms > KV2_PROFILE_STALL_MS ||
        cfg->stall_timeout_ms <= KV2_PROFILE_MARGIN_MS) {
        return false;
    }
    if (cfg->max_duty_pct < 1 || cfg->max_duty_pct > KV2_HARD_MAX_DUTY_PCT) {
        return false;
    }
    if (!isfinite(cfg->max_rpm) || cfg->max_rpm < 5.0f || cfg->max_rpm > KV2_HARD_MAX_RPM) {
        return false;
    }
    if (cfg->watchdog_ms < KV2_HARD_MIN_WATCHDOG_MS || cfg->watchdog_ms > KV2_HARD_MAX_WATCHDOG_MS) {
        return false;
    }
    if (cfg->reversal_deadtime_ms < KV2_HARD_MIN_REVERSAL_MS ||
        cfg->reversal_deadtime_ms > KV2_HARD_MAX_REVERSAL_MS) {
        return false;
    }
    if (cfg->stall_timeout_ms < KV2_HARD_MIN_STALL_TIMEOUT_MS ||
        cfg->stall_timeout_ms > KV2_HARD_MAX_STALL_TIMEOUT_MS) {
        return false;
    }
    return true;
}

bool kv2_config_all_ppr_calibrated(const Kv2Config *cfg)
{
    if (cfg == NULL) {
        return false;
    }
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (!isfinite(cfg->encoder_ppr[i]) || cfg->encoder_ppr[i] < 1.0f) {
            return false;
        }
    }
    return true;
}

void kv2_config_to_blob(const Kv2Config *cfg, Kv2ConfigBlob *blob)
{
    memset(blob, 0, sizeof(*blob));
    blob->magic = KV2_CONFIG_MAGIC;
    blob->schema_version = KV2_CONFIG_SCHEMA_VERSION;
    blob->struct_size = (uint16_t)sizeof(*blob);
    blob->revision = cfg->revision;
    blob->generation = cfg->generation;
    memcpy(blob->encoder_ppr, cfg->encoder_ppr, sizeof(blob->encoder_ppr));
    memcpy(blob->motor_invert, cfg->motor_invert, sizeof(blob->motor_invert));
    memcpy(blob->pid_kp, cfg->pid_kp, sizeof(blob->pid_kp));
    memcpy(blob->pid_ki, cfg->pid_ki, sizeof(blob->pid_ki));
    memcpy(blob->pid_kd, cfg->pid_kd, sizeof(blob->pid_kd));
    memcpy(blob->pid_ff, cfg->pid_ff, sizeof(blob->pid_ff));
    blob->max_duty_pct = cfg->max_duty_pct;
    blob->watchdog_ms = cfg->watchdog_ms;
    blob->reversal_deadtime_ms = cfg->reversal_deadtime_ms;
    blob->max_rpm = cfg->max_rpm;
    blob->stall_timeout_ms = cfg->stall_timeout_ms;
    blob->crc32 = kv2_crc32(blob, offsetof(Kv2ConfigBlob, crc32));
}

bool kv2_config_from_blob(const Kv2ConfigBlob *blob, Kv2Config *cfg)
{
    if (blob == NULL || cfg == NULL) {
        return false;
    }
    if (blob->magic != KV2_CONFIG_MAGIC ||
        blob->schema_version != KV2_CONFIG_SCHEMA_VERSION ||
        blob->struct_size != sizeof(*blob) ||
        blob->revision == 0u ||
        blob->generation == 0u) {
        return false;
    }
    if (blob->crc32 != kv2_crc32(blob, offsetof(Kv2ConfigBlob, crc32))) {
        return false;
    }
    Kv2Config tmp;
    memset(&tmp, 0, sizeof(tmp));
    tmp.revision = blob->revision;
    tmp.generation = blob->generation;
    tmp.persisted = true;
    memcpy(tmp.encoder_ppr, blob->encoder_ppr, sizeof(tmp.encoder_ppr));
    memcpy(tmp.motor_invert, blob->motor_invert, sizeof(tmp.motor_invert));
    memcpy(tmp.pid_kp, blob->pid_kp, sizeof(tmp.pid_kp));
    memcpy(tmp.pid_ki, blob->pid_ki, sizeof(tmp.pid_ki));
    memcpy(tmp.pid_kd, blob->pid_kd, sizeof(tmp.pid_kd));
    memcpy(tmp.pid_ff, blob->pid_ff, sizeof(tmp.pid_ff));
    tmp.max_duty_pct = blob->max_duty_pct;
    tmp.watchdog_ms = blob->watchdog_ms;
    tmp.reversal_deadtime_ms = blob->reversal_deadtime_ms;
    tmp.max_rpm = blob->max_rpm;
    /* Preserve stricter limits and calibration from a valid pre-B2 slot.
     * Narrow the RAM copy only. Do not rewrite either NVS slot at boot. */
    if (tmp.max_rpm > KV2_PROFILE_MAX_RPM && tmp.max_rpm <= KV2_HARD_MAX_RPM) {
        tmp.max_rpm = KV2_PROFILE_MAX_RPM;
        tmp.persisted = false;
    }
    tmp.stall_timeout_ms = blob->stall_timeout_ms;
    if (!kv2_config_validate(&tmp)) {
        return false;
    }
    *cfg = tmp;
    return true;
}

bool kv2_ground_profile_matches(const Kv2Config *cfg)
{
    static const float ppr[] = KV2_PROFILE_PPR;
    if (!KV2_PROFILE_GROUND_READY || !kv2_config_validate(cfg) ||
        cfg->stall_timeout_ms != KV2_PROFILE_STALL_MS) {
        return false;
    }
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        if (cfg->encoder_ppr[i] != ppr[i]) {
            return false;
        }
    }
    return true;
}
