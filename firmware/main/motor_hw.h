#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "karv2/hw_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

void kv2_motor_hw_safe_boot(void);
esp_err_t kv2_motor_hw_init(void);
bool kv2_motor_hw_force_zero(void);
bool kv2_motor_hw_apply(const int16_t applied_duty_pct[KV2_WHEEL_COUNT],
                        const uint8_t motor_invert[KV2_WHEEL_COUNT]);
uint8_t kv2_motor_hw_read_inhibit(void);

#ifdef __cplusplus
}
#endif
