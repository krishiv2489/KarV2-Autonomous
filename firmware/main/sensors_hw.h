#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "karv2/hw_pins.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t sample_seq;
    uint64_t stamp_us;

    bool encoders_initialized;
    bool encoder_valid[KV2_WHEEL_COUNT];
    int64_t encoder_count[KV2_WHEEL_COUNT];
    uint32_t encoder_error_count;

    bool imu_initialized;
    bool imu_valid;
    uint8_t imu_identity;
    uint8_t imu_address;
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    int16_t temp_raw;
    float accel_m_s2[3];
    float gyro_rad_s[3];
    float temperature_c;
    uint32_t imu_error_count;
} Kv2SensorSnapshot;

typedef struct {
    pcnt_unit_handle_t counters[KV2_WHEEL_COUNT];
    i2c_master_bus_handle_t i2c_bus;
    i2c_master_dev_handle_t imu_dev;
    bool encoders_initialized;
    bool imu_initialized;
    SemaphoreHandle_t mutex;
    TaskHandle_t task;
    Kv2SensorSnapshot snapshot;
} Kv2SensorContext;

esp_err_t kv2_sensors_init(Kv2SensorContext *ctx);
esp_err_t kv2_sensors_start(Kv2SensorContext *ctx);
bool kv2_sensors_get_snapshot(const Kv2SensorContext *ctx, Kv2SensorSnapshot *out);

#ifdef __cplusplus
}
#endif
