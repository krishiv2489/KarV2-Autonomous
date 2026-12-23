#pragma once
#include "sdkconfig.h"
#include "driver/i2c_master.h"
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
#if defined(CONFIG_KARV2_SONAR) || defined(CONFIG_KARV2_TOF)
#define KV2_RANGES 1
void kv2_ranges_start(i2c_master_bus_handle_t bus);
bool kv2_range_take(uint8_t *sensor, uint64_t *stamp, uint16_t *mm);
void kv2_range_record(uint8_t sensor, uint16_t mm);
void kv2_tof_start(i2c_master_bus_handle_t bus);
#endif
#ifdef __cplusplus
}
#endif
