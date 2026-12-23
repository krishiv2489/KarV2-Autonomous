#pragma once
#include "driver/i2c_master.h"

// Only the operations used by the pinned VL53L0X library. One low-priority
// task owns this handle. ESP-IDF arbitrates individual shared-bus transfers.
class TwoWire {
    uint8_t tx[32]{}, rx[32]{};
    unsigned used = 0, at = 0, length = 0;
public:
    i2c_master_dev_handle_t device = nullptr;
    bool failed = false;
    void beginTransmission(uint8_t address) {
        used = 0;
        if (address != 0x29) failed = true;
    }
    void write(uint8_t value) {
        if (used < sizeof tx) tx[used++] = value;
        else failed = true;
    }
    uint8_t endTransmission() {
        // A lone register index precedes a read. Submit as one combined transaction.
        if (!failed && used > 1 && i2c_master_transmit(device, tx, used, 5) != ESP_OK)
            failed = true;
        return failed ? 4 : 0;
    }
    void requestFrom(uint8_t address, uint8_t count) {
        length = at = 0;
        if (failed || address != 0x29 || used != 1 || count > sizeof rx ||
            i2c_master_transmit_receive(device, tx, 1, rx, count, 5) != ESP_OK) {
            failed = true;
            return;
        }
        length = count;
    }
    uint8_t read() {
        if (at < length) return rx[at++];
        failed = true;
        return 0;
    }
};
extern TwoWire Wire;
