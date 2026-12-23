#include "sensors_hw.h"

#include <string.h>

#include "esp_timer.h"

static const int k_encoder_pins[KV2_WHEEL_COUNT] = {
    [KV2_WHEEL_FL] = KV2_ENC_FL_GPIO,
    [KV2_WHEEL_FR] = KV2_ENC_FR_GPIO,
    [KV2_WHEEL_RL] = KV2_ENC_RL_GPIO,
    [KV2_WHEEL_RR] = KV2_ENC_RR_GPIO,
};

static const float k_accel_scale_m_s2 = 9.80665f / 16384.0f;
static const float k_gyro_scale_rad_s = (float)(3.14159265358979323846 / 180.0) / 131.0f;

static int16_t read_be16(const uint8_t *bytes)
{
    const uint16_t raw = ((uint16_t)bytes[0] << 8) | bytes[1];
    return (int16_t)raw;
}

static esp_err_t imu_write(Kv2SensorContext *ctx, uint8_t reg, uint8_t value)
{
    uint8_t data[2] = {reg, value};
    return i2c_master_transmit(ctx->imu_dev, data, sizeof(data), 50);
}

static esp_err_t imu_read(Kv2SensorContext *ctx, uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(ctx->imu_dev, &reg, 1, data, len, 50);
}

static bool init_encoders(Kv2SensorContext *ctx)
{
    bool all_ok = true;
    for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
        const pcnt_unit_config_t unit_cfg = {
            .low_limit = -30000,
            .high_limit = 30000,
            .flags.accum_count = 1,
        };
        esp_err_t err = pcnt_new_unit(&unit_cfg, &ctx->counters[i]);
        if (err != ESP_OK) {
            all_ok = false;
            ctx->counters[i] = NULL;
            continue;
        }
        const pcnt_glitch_filter_config_t filter = {.max_glitch_ns = KV2_PCNT_GLITCH_NS};
        err = pcnt_unit_set_glitch_filter(ctx->counters[i], &filter);
        if (err == ESP_OK) {
            const pcnt_chan_config_t chan_cfg = {
                .edge_gpio_num = k_encoder_pins[i],
                .level_gpio_num = -1,
            };
            pcnt_channel_handle_t ch = NULL;
            err = pcnt_new_channel(ctx->counters[i], &chan_cfg, &ch);
            if (err == ESP_OK) {
                err = pcnt_channel_set_edge_action(
                    ch,
                    PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                    PCNT_CHANNEL_EDGE_ACTION_HOLD);
            }
            if (err == ESP_OK) {
                err = pcnt_unit_add_watch_point(ctx->counters[i], 30000);
            }
            if (err == ESP_OK) {
                err = pcnt_unit_add_watch_point(ctx->counters[i], -30000);
            }
            if (err == ESP_OK) {
                err = pcnt_unit_enable(ctx->counters[i]);
            }
            if (err == ESP_OK) {
                err = pcnt_unit_clear_count(ctx->counters[i]);
            }
            if (err == ESP_OK) {
                err = pcnt_unit_start(ctx->counters[i]);
            }
        }
        if (err != ESP_OK) {
            all_ok = false;
            ctx->counters[i] = NULL;
        }
    }
    return all_ok;
}

static bool init_imu(Kv2SensorContext *ctx)
{
    const i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = (gpio_num_t)KV2_I2C_SDA_GPIO,
        .scl_io_num = (gpio_num_t)KV2_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    if (i2c_new_master_bus(&bus_cfg, &ctx->i2c_bus) != ESP_OK) {
        return false;
    }

    uint16_t addr = 0x68;
    if (i2c_master_probe(ctx->i2c_bus, addr, 50) != ESP_OK) {
        addr = 0x69;
        if (i2c_master_probe(ctx->i2c_bus, addr, 50) != ESP_OK) {
            return false;
        }
    }

    const i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = KV2_IMU_I2C_HZ,
    };
    if (i2c_master_bus_add_device(ctx->i2c_bus, &dev_cfg, &ctx->imu_dev) != ESP_OK) {
        return false;
    }

    uint8_t identity = 0;
    if (imu_read(ctx, 0x75, &identity, 1) != ESP_OK) {
        return false;
    }
    if (identity != 0x68 && identity != 0x70) {
        return false;
    }

    ctx->snapshot.imu_identity = identity;
    ctx->snapshot.imu_address = (uint8_t)addr;

    /* Verified MPU6050/MPU6500 register initialization sequence (±2g, ±250 dps, DLPF ~42 Hz). */
    if (imu_write(ctx, 0x6B, 0x01) != ESP_OK) return false;
    vTaskDelay(pdMS_TO_TICKS(100));
    if (imu_write(ctx, 0x6C, 0x00) != ESP_OK) return false;
    if (imu_write(ctx, 0x1A, 0x03) != ESP_OK) return false;
    if (imu_write(ctx, 0x1B, 0x00) != ESP_OK) return false;
    if (imu_write(ctx, 0x1C, 0x00) != ESP_OK) return false;
    if (identity == 0x70 && imu_write(ctx, 0x1D, 0x03) != ESP_OK) {
        return false;
    }
    return true;
}

static void sensor_task(void *arg)
{
    Kv2SensorContext *ctx = (Kv2SensorContext *)arg;
    Kv2SensorSnapshot sample;
    memset(&sample, 0, sizeof(sample));
    sample.encoders_initialized = ctx->encoders_initialized;
    sample.imu_initialized = ctx->imu_initialized;
    sample.imu_identity = ctx->snapshot.imu_identity;
    sample.imu_address = ctx->snapshot.imu_address;

    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period_ticks = pdMS_TO_TICKS(KV2_SENSOR_PERIOD_MS);

    for (;;) {
        const uint64_t now_us = (uint64_t)esp_timer_get_time();
        sample.sample_seq++;
        sample.stamp_us = now_us;
        sample.encoders_initialized = ctx->encoders_initialized;
        sample.imu_initialized = ctx->imu_initialized;

        for (int i = 0; i < KV2_WHEEL_COUNT; ++i) {
            if (ctx->counters[i] == NULL) {
                sample.encoder_valid[i] = false;
                continue;
            }
            int count = 0;
            if (pcnt_unit_get_count(ctx->counters[i], &count) != ESP_OK) {
                sample.encoder_valid[i] = false;
                sample.encoder_error_count++;
                continue;
            }
            sample.encoder_count[i] = (int64_t)count;
            sample.encoder_valid[i] = true;
        }

        if (ctx->imu_initialized) {
            uint8_t d[14] = {0};
            if (imu_read(ctx, 0x3B, d, sizeof(d)) == ESP_OK) {
                sample.accel_raw[0] = read_be16(&d[0]);
                sample.accel_raw[1] = read_be16(&d[2]);
                sample.accel_raw[2] = read_be16(&d[4]);
                sample.temp_raw = read_be16(&d[6]);
                sample.gyro_raw[0] = read_be16(&d[8]);
                sample.gyro_raw[1] = read_be16(&d[10]);
                sample.gyro_raw[2] = read_be16(&d[12]);
                for (int i = 0; i < 3; ++i) {
                    sample.accel_m_s2[i] = (float)sample.accel_raw[i] * k_accel_scale_m_s2;
                    sample.gyro_rad_s[i] = (float)sample.gyro_raw[i] * k_gyro_scale_rad_s;
                }
                if (sample.imu_identity == 0x70) {
                    sample.temperature_c = (float)sample.temp_raw / 333.87f + 21.0f;
                } else {
                    sample.temperature_c = (float)sample.temp_raw / 340.0f + 36.53f;
                }
                sample.imu_valid = true;
            } else {
                sample.imu_valid = false;
                sample.imu_error_count++;
            }
        } else {
            sample.imu_valid = false;
        }

        xSemaphoreTake(ctx->mutex, portMAX_DELAY);
        ctx->snapshot = sample;
        xSemaphoreGive(ctx->mutex);

        vTaskDelayUntil(&last_wake, period_ticks > 0 ? period_ticks : 1);
    }
}

esp_err_t kv2_sensors_init(Kv2SensorContext *ctx)
{
    if (ctx == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(ctx, 0, sizeof(*ctx));
    ctx->mutex = xSemaphoreCreateMutex();
    if (ctx->mutex == NULL) {
        return ESP_ERR_NO_MEM;
    }
    ctx->encoders_initialized = init_encoders(ctx);
    ctx->imu_initialized = init_imu(ctx);
    ctx->snapshot.encoders_initialized = ctx->encoders_initialized;
    ctx->snapshot.imu_initialized = ctx->imu_initialized;
    return (ctx->encoders_initialized && ctx->imu_initialized) ? ESP_OK : ESP_ERR_NOT_FOUND;
}

esp_err_t kv2_sensors_start(Kv2SensorContext *ctx)
{
    if (ctx == NULL || ctx->mutex == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    if (xTaskCreate(sensor_task, "kv2_sensors", 4096, ctx, 6, &ctx->task) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool kv2_sensors_get_snapshot(const Kv2SensorContext *ctx, Kv2SensorSnapshot *out)
{
    if (ctx == NULL || out == NULL || ctx->mutex == NULL) {
        return false;
    }
    if (xSemaphoreTake(ctx->mutex, pdMS_TO_TICKS(20)) != pdTRUE) {
        return false;
    }
    *out = ctx->snapshot;
    xSemaphoreGive(ctx->mutex);
    return true;
}
