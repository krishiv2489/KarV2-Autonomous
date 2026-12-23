#include "ranges.h"
#include "karv2/ranging.h"
#include "karv2/hw_pins.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <VL53L0X.h>

TwoWire Wire;

static void tof_task(void *)
{
    VL53L0X sensor;
    sensor.setTimeout(100);
    bool running = sensor.init() && !Wire.failed;
    if (running) sensor.startContinuous(100);
    uint32_t last = millis();
    for (;;) {
        // Poll once per tick interval, never wait for data in the control or IMU task.
        if (running && !Wire.failed && (sensor.readReg(VL53L0X::RESULT_INTERRUPT_STATUS) & 7)) {
            uint8_t result[12] = {};
            sensor.readMulti(VL53L0X::RESULT_RANGE_STATUS, result, sizeof result);
            sensor.writeReg(VL53L0X::SYSTEM_INTERRUPT_CLEAR, 1);
            const uint16_t distance = (uint16_t(result[10]) << 8) | result[11];
            kv2_range_record(2, Wire.failed ? 0 : kv2_tof_mm(result[0], distance));
            last = millis();
        } else if (millis() - last >= 200) {
            kv2_range_record(2, 0);
            last = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

extern "C" void kv2_tof_start(i2c_master_bus_handle_t bus)
{
    i2c_device_config_t cfg = {};
    cfg.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    cfg.device_address = 0x29;
    cfg.scl_speed_hz = KV2_IMU_I2C_HZ;
    if (i2c_master_bus_add_device(bus, &cfg, &Wire.device) == ESP_OK)
        xTaskCreate(tof_task, "kv2_tof", 4096, nullptr, 2, nullptr);
}
