#pragma once

#include <stdbool.h>
#include "karv2/hw_pins.h"

/* The sole conversion from rover-forward duty to electrical bridge polarity.
 * Positive drives RPWM, negative drives LPWM. Never feed this back to odometry. */
static inline bool kv2_bridge_duty(int logical, uint8_t invert, int *directed)
{
    *directed = 0;
    if (logical < -KV2_HARD_MAX_DUTY_PCT || logical > KV2_HARD_MAX_DUTY_PCT || invert > 1u) {
        return false;
    }
    *directed = invert ? -logical : logical;
    return true;
}
