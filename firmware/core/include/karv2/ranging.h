#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { KV2_SONAR_INTERVAL_US = 65000, KV2_ECHO_TIMEOUT_US = 30000 };
typedef struct {
    uint64_t fired;
    uint64_t rise;
    uint64_t fall;
    bool waiting;
} Kv2Echo;

static inline void kv2_echo_edge(Kv2Echo *e, uint64_t now, bool high)
{
    if (!e->waiting || e->fall || now < e->fired || now-e->fired >= KV2_ECHO_TIMEOUT_US) return;
    if (high && !e->rise) e->rise = now;
    if (!high && e->rise && now > e->rise) e->fall = now;
}

/* Zero is invalid. Never convert a timeout or a bad range to free space. */
static inline bool kv2_echo_poll(Kv2Echo *e, uint64_t now, uint16_t *mm)
{
    if (!e->waiting || (!e->fall && now-e->fired < KV2_ECHO_TIMEOUT_US)) return false;
    e->waiting = false;
    uint32_t distance = e->fall ? ((e->fall-e->rise)*343 + 1000)/2000 : 0;
    *mm = distance >= 20 && distance <= 4000 ? distance : 0;
    return true;
}

static inline uint16_t kv2_tof_mm(uint8_t status, uint16_t distance)
{
    return ((status >> 3) & 15) == 11 && distance >= 30 && distance <= 2000 ? distance : 0;
}
