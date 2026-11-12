/*
 * This file is part of Windburst Project
 */

#pragma once

#include "../../port/platform.h"
#include <stdint.h>
#include <stddef.h>
#if WB_PLATFORM_ESP32
#include "driver/i2c_master.h"
#elif WB_PLATFORM_STM32
#include "pinmap.h"
#endif

struct I2CBus_config_t {
    uint8_t ioSdaGpio;
    uint8_t ioSclGpio;
    uint8_t addr;
    uint32_t bus_clock_speed;
};

enum I2CBus_device_e {
    I2C_DEVICE_0,
    I2C_DEVICE_1,
    I2C_DEVICE_2,
    I2C_DEVICE_3,
    I2C_DEVICE_4,
    I2C_DEVICE_5,
    I2C_DEVICE_COUNT_MAX
};

#if WB_PLATFORM_ESP32
// ESP32 (ESP-IDF): the I2C master driver (esp_driver_i2c). A device is a handle with its address in it, so the bus keeps a handle per address
// it has talked to (created on first use, up to kMaxDevices; the oldest is given up when there are more): I2CSetAddress() only
// changes which one the next transaction uses, as it did with Wire. One thread at a time, as before.
class I2CBus {
public:
    I2CBus(I2CBus_device_e port)
        : _port(port) {}
    I2CBus(const I2CBus&) = delete;
    I2CBus& operator=(const I2CBus&) = delete;

    bool I2CInit(const I2CBus_config_t& config) {
        end();
        _config = config;
        _addr = config.addr;
        if (config.ioSdaGpio == 255 || config.ioSclGpio == 255) return false;
        i2c_master_bus_config_t bc = {};
        bc.i2c_port = (i2c_port_num_t)_port;
        bc.sda_io_num = (gpio_num_t)config.ioSdaGpio;
        bc.scl_io_num = (gpio_num_t)config.ioSclGpio;
        bc.clk_source = I2C_CLK_SRC_DEFAULT;
        bc.glitch_ignore_cnt = 7;
        bc.trans_queue_depth = 0;                                // synchronous transfers only
        bc.flags.enable_internal_pullup = true;                  // (as Wire.begin did; the board's own pull-ups do the real work)
        if (i2c_new_master_bus(&bc, &_bus) != ESP_OK) { _bus = nullptr; return false; }
        return true;
    }

    // Gives the bus back (devices first). Another I2CInit() starts it again.
    void end() {
        for (int i = 0; i < kMaxDevices; i++) {
            if (_dev[i].h) { i2c_master_bus_rm_device(_dev[i].h); _dev[i] = Dev(); }
        }
        _cur = nullptr; _curAddr = 0xFF; _next = 0;
        if (_bus) { i2c_del_master_bus(_bus); _bus = nullptr; }
    }

    bool I2CReadRegister(
        uint8_t reg,
        uint8_t* buf,
        uint8_t length
    ) {
        if (buf == nullptr || length == 0) {
            return false;
        }
        i2c_master_dev_handle_t d = device();
        if (!d) return false;
        return done(i2c_master_transmit_receive(d, &reg, 1, buf, length, kTimeoutMs));
    }

    bool I2CWriteRegister(uint8_t reg, uint8_t value) {
        i2c_master_dev_handle_t d = device();
        if (!d) return false;
        const uint8_t out[2] = {reg, value};
        return done(i2c_master_transmit(d, out, 2, kTimeoutMs));
    }

    // One byte, nothing after it: a command for chips without registers (MS5611).
    bool I2CWriteByte(uint8_t value) {
        i2c_master_dev_handle_t d = device();
        if (!d) return false;
        return done(i2c_master_transmit(d, &value, 1, kTimeoutMs));
    }

    // Select the device address for the next transactions (several sensors on one bus share this object).
    void I2CSetAddress(uint8_t addr) { _addr = addr; }

    // Raw transfers to ANY address, whatever I2CSetAddress() selected (and without changing it): bytes out in one transaction, bytes in
    // in one transaction. For chips with their own register layout (the VL53 lidars, 16-bit register numbers).
    bool I2CTransmit(uint8_t addr, const uint8_t* data, size_t length) {
        i2c_master_dev_handle_t d = deviceFor(addr);
        if (!d || !data || !length) return false;
        return done(i2c_master_transmit(d, data, length, kTimeoutMs));
    }
    bool I2CReceive(uint8_t addr, uint8_t* buf, size_t length) {
        i2c_master_dev_handle_t d = deviceFor(addr);
        if (!d || !buf || !length) return false;
        return done(i2c_master_receive(d, buf, length, kTimeoutMs));
    }

    // The driver's bus handle, for code that talks to its own device on this bus (i2c_master_bus_add_device). There is no
    // TwoWire here: libraries that need one (the Pololu VL53 drivers) cannot run on this driver.
    i2c_master_bus_handle_t I2CGetBusHandle() { return _bus; }

    I2CBus_device_e I2CGetPort() {
        return _port;
    }

private:
    static constexpr int kMaxDevices = 6;
    static constexpr int kTimeoutMs = 20;                        // a transaction is some hundred microseconds: this is only the way out of a stuck bus
    struct Dev { uint8_t addr = 0; i2c_master_dev_handle_t h = nullptr; };

    // The handle for the current address (made on first use).
    i2c_master_dev_handle_t device() { return deviceFor(_addr); }
    i2c_master_dev_handle_t deviceFor(uint8_t addr) {
        if (!_bus) return nullptr;
        if (_cur && _curAddr == addr) return _cur;
        for (int i = 0; i < kMaxDevices; i++) {
            if (_dev[i].h && _dev[i].addr == addr) { _cur = _dev[i].h; _curAddr = addr; return _cur; }
        }
        int slot = -1;
        for (int i = 0; i < kMaxDevices; i++) if (!_dev[i].h) { slot = i; break; }
        if (slot < 0) {                                          // full: the oldest goes (round robin)
            slot = _next; _next = (uint8_t)((_next + 1) % kMaxDevices);
            if (_dev[slot].h == _cur) { _cur = nullptr; _curAddr = 0xFF; }
            i2c_master_bus_rm_device(_dev[slot].h); _dev[slot] = Dev();
        }
        i2c_device_config_t dc = {};
        dc.dev_addr_length = I2C_ADDR_BIT_LEN_7;
        dc.device_address = addr;
        dc.scl_speed_hz = _config.bus_clock_speed;
        if (i2c_master_bus_add_device(_bus, &dc, &_dev[slot].h) != ESP_OK) { _dev[slot].h = nullptr; return nullptr; }
        _dev[slot].addr = addr;
        _cur = _dev[slot].h; _curAddr = addr;
        return _cur;
    }

    // A transaction that timed out leaves a device holding the bus: pulse it free, so that the next one has a chance.
    bool done(esp_err_t e) {
        if (e == ESP_OK) return true;
        if (e == ESP_ERR_TIMEOUT && _bus) i2c_master_bus_reset(_bus);
        return false;
    }

    i2c_master_bus_handle_t _bus = nullptr;
    Dev _dev[kMaxDevices];
    i2c_master_dev_handle_t _cur = nullptr;
    uint8_t _curAddr = 0xFF;
    uint8_t _next = 0;
    I2CBus_config_t _config{};
    uint8_t _addr = 0;
    I2CBus_device_e _port;
};
#else
// Everything else: STM32 (STM32duino's Wire) and the PC test build (the stub's Wire).
class I2CBus {
public:
#if WB_PLATFORM_STM32
    // STM32: the I2C instance (I2C1, I2C2 ...) is the one the two pins belong to; the device number does not matter.
    I2CBus(I2CBus_device_e port)
        : _wire(), _port(port) {}
#else
    I2CBus(I2CBus_device_e port)
        : _wire((int)port), _port(port) {}
#endif

    bool I2CInit(const I2CBus_config_t& config) {
        _config = config;
        _addr = config.addr;

#if WB_PLATFORM_STM32
        if (config.ioSdaGpio == 255 || config.ioSclGpio == 255) return false;
        void* sda = pinmap_peripheral((PinName)config.ioSdaGpio, PinMap_I2C_SDA);
        void* scl = pinmap_peripheral((PinName)config.ioSclGpio, PinMap_I2C_SCL);
        if (!sda || sda != scl) return false;                   // the two pins must be SDA and SCL of the same I2C
        _wire.setSDA((PinName)config.ioSdaGpio);
        _wire.setSCL((PinName)config.ioSclGpio);
        _wire.begin();
        _wire.setClock(config.bus_clock_speed);
        return true;
#else
        return _wire.begin(
            config.ioSdaGpio,
            config.ioSclGpio,
            config.bus_clock_speed
        );
#endif
    }

    bool I2CReadRegister(
        uint8_t reg,
        uint8_t* buf,
        uint8_t length
    ) {
        if (buf == nullptr || length == 0) {
            return false;
        }

        _wire.beginTransmission(_addr);
        _wire.write(reg);

        if (_wire.endTransmission(false) != 0) {
            return false;
        }

        if (_wire.requestFrom(
                static_cast<int>(_addr),
                static_cast<int>(length)
            ) != length) {
            return false;
        }

        for (uint8_t i = 0; i < length; i++) {
            buf[i] = _wire.read();
        }

        return true;
    }

    bool I2CWriteRegister(uint8_t reg, uint8_t value) {
        _wire.beginTransmission(_addr);
        _wire.write(reg);
        _wire.write(value);

        return _wire.endTransmission() == 0;
    }

    // One byte, nothing after it: a command for chips without registers (MS5611).
    bool I2CWriteByte(uint8_t value) {
        _wire.beginTransmission(_addr);
        _wire.write(value);

        return _wire.endTransmission() == 0;
    }

    // Select the device address for the next transactions (several sensors on one bus share this object).
    void I2CSetAddress(uint8_t addr) { _addr = addr; }

    // Raw transfers to ANY address, whatever I2CSetAddress() selected (and without changing it): bytes out in one transaction, bytes in
    // in one transaction. For chips with their own register layout (the VL53 lidars, 16-bit register numbers).
    bool I2CTransmit(uint8_t addr, const uint8_t* data, size_t length) {
        if (!data || !length) return false;
        _wire.beginTransmission(addr);
        for (size_t i = 0; i < length; i++) _wire.write(data[i]);
        return _wire.endTransmission() == 0;
    }
    bool I2CReceive(uint8_t addr, uint8_t* buf, size_t length) {
        if (!buf || !length) return false;
        if (_wire.requestFrom(static_cast<int>(addr), static_cast<int>(length)) != length) return false;
        for (size_t i = 0; i < length; i++) buf[i] = _wire.read();
        return true;
    }

    // The underlying TwoWire, for libraries that drive the bus themselves (Pololu VL53 drivers).
    TwoWire* I2CGetWire() { return &_wire; }

    I2CBus_device_e I2CGetPort() {
        return _port;
    }

private:
    TwoWire _wire;
    I2CBus_config_t _config{};
    uint8_t _addr = 0;
    I2CBus_device_e _port;
};
#endif  // ESP_PLATFORM