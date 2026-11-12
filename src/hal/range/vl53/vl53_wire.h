/*
 * This file is part of Windburst Project
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include "../../bus/bus_i2c.h"
#if defined(ESP_PLATFORM)
#include "../../../port/clock.h"                         // millis(), delay(), delayMicroseconds()
#else
#include <Arduino.h>
#endif

// ============================================================================
// What Pololu's VL53L0X / VL53L1X libraries (this directory) need from "a Wire": five calls. They are a transaction buffer on
// top of I2CBus::I2CTransmit / I2CReceive, which go to the address the library gives and leave I2CBus's own selected address alone
// (other sensors share that bus). The library writes a register number and its data in one transaction, and reads in another:
// the stop between them is what ST's chips are used to.
// ============================================================================
class Vl53Wire {
public:
    void attach(I2CBus& bus) { bus_ = &bus; }
    void beginTransmission(uint8_t address) { addr_ = address; tx_n_ = 0; }
    size_t write(uint8_t v) { if (tx_n_ >= sizeof(tx_)) return 0; tx_[tx_n_++] = v; return 1; }
    uint8_t endTransmission(bool = true) { return bus_ && bus_->I2CTransmit(addr_, tx_, tx_n_) ? 0 : 4; }     // (Wire: 0 = ok, 4 = other error)
    uint8_t requestFrom(uint8_t address, uint8_t count) {
        rx_i_ = rx_n_ = 0;
        if (!bus_ || count > sizeof(rx_) || !bus_->I2CReceive(address, rx_, count)) return 0;
        rx_n_ = count;
        return count;
    }
    int read() { return rx_i_ < rx_n_ ? rx_[rx_i_++] : -1; }
private:
    I2CBus* bus_ = nullptr;
    uint8_t addr_ = 0, tx_[32] = {}, rx_[16] = {};
    size_t tx_n_ = 0, rx_n_ = 0, rx_i_ = 0;
};