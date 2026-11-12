/*
 * This file is part of Windburst Project
 */

#pragma once
#include "../../config/fast_code.h"

// WB_SPI_DIRECT (the burst read through the SPI controller's registers) is gone from this file: always 0, and the build flag
// -DWB_SPI_DIRECT=1 is an error. setDirect() is kept for the callers and returns false.
#ifndef WB_SPI_DIRECT
#define WB_SPI_DIRECT 0
#elif WB_SPI_DIRECT
#error "WB_SPI_DIRECT was removed from bus_spi.h"
#endif

#if defined(ESP_PLATFORM)
// ============================================================================
// ESP32 (ESP-IDF): the SPI master driver (esp_driver_spi), no DMA, polling transfers, the chip select driven by hand.
//   - Each transfer is one or more polling transactions of at most 64 bytes (the controller's own buffer: no DMA set-up, no
//     bounce buffers); the chip select stays low between the pieces, so a burst longer than 64 bytes is still one burst.
//   - A device of the driver has one clock. The bus keeps two (the slow one for writes, the fast one for reads) when the host has
//     room for them, and otherwise swaps one device between the two clocks - rare: the flight loop only reads.
//   - Needs CONFIG_SPI_MASTER_IN_IRAM=y (and FREERTOS_IN_IRAM) to run while the flash is busy, and CONFIG_GPIO_CTRL_FUNC_IN_IRAM.
//   - No direct register path (the controller's registers poked from the flight loop): setDirect() stays false and the callers
//     keep the driver's path. Measure first; a direct path can be built on this driver if the reads turn out too slow.
// ============================================================================
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "driver/gpio.h"
#include "driver/spi_master.h"
#include "hal/gpio_ll.h"
#include "soc/gpio_struct.h"

struct SPIBus_config_t
{
    uint8_t ioSckGpio;
    uint8_t ioSdiGpio;   // MOSI: MCU -> device
    uint8_t ioSdoGpio;   // MISO: device -> MCU
    uint8_t ioCsGpio;

    uint32_t bus_clock_slow_hz = 1000000;
    uint32_t bus_clock_fast_hz = 8000000;
    uint8_t spi_mode = 3;            // 0 .. 3 (the IMUs, the barometers and the flow sensor want 3, the nRF24 radio 0)
};

// SPI_DEVICE_0 = SPI2_HOST (FSPI on the S3, HSPI on the classic ESP32), SPI_DEVICE_1 = SPI3_HOST (HSPI on the S3, VSPI on the classic ESP32).
enum SPIBus_device_e
{
    SPI_DEVICE_0 = 0,
    SPI_DEVICE_1 = 1,
    SPI_DEVICE_COUNT_MAX
};

class SPIBus {
public:
    SPIBus(SPIBus_device_e port = SPI_DEVICE_0)
        : _host(port)
    {
    }
    SPIBus(const SPIBus&) = delete;
    SPIBus& operator=(const SPIBus&) = delete;

    // The clock of the burst reads (SPIReadRegisterMask with a buffer): the chip's limit, set once the chip is known. Writes and
    // single-register reads keep the slow clock.
    void setFastClock(uint32_t hz)
    {
        _config.bus_clock_fast_hz = hz;
        if (_fast) { spi_bus_remove_device(_fast); _fast = nullptr; }     // made again at the new clock on the next read
    }
    uint32_t fastClock() const { return _config.bus_clock_fast_hz; }
    // No direct register path: always false, the callers stay on the driver.
    bool setDirect(bool on) { (void)on; return false; }
    bool direct() const { return false; }

    bool SPIInit(const SPIBus_config_t& config)
    {
        end();
        _config = config;
        if (!csOk(_config.ioCsGpio)) return false;

        spi_bus_config_t bc = {};
        bc.mosi_io_num = _config.ioSdiGpio;
        bc.miso_io_num = _config.ioSdoGpio;
        bc.sclk_io_num = _config.ioSckGpio;
        bc.quadwp_io_num = -1; bc.quadhd_io_num = -1;
        bc.data4_io_num = -1; bc.data5_io_num = -1; bc.data6_io_num = -1; bc.data7_io_num = -1;
        bc.max_transfer_sz = 0;                                  // (no DMA: the controller's 64 bytes)
        bc.flags = SPICOMMON_BUSFLAG_MASTER;
        if (spi_bus_initialize(hostId(), &bc, SPI_DMA_DISABLED) != ESP_OK) return false;
        _ownsBus = true;
        initCs(_config.ioCsGpio);
        _initialized = true;
        if (!dev(true)) { end(); return false; }
        return true;
    }

    // A second device on a bus another SPIBus has started (SPIInit): its own CS pin, the host's pins and clocks. The host must
    // outlive this object (end() this one first); both must be used from the same thread (or under one lock).
    bool SPIInitShared(SPIBus& host, uint8_t csGpio)
    {
        if (!host._initialized || !csOk(csGpio) || csGpio == host._config.ioCsGpio) return false;
        end();
        _config = host._config;
        _config.ioCsGpio = csGpio;
        _host = host._host;
        _ownsBus = false;
        initCs(csGpio);
        _initialized = true;
        if (!dev(true)) { end(); return false; }
        return true;
    }

    // Gives the devices back, and the bus when this object started it.
    void end()
    {
        if (_slow) { spi_bus_remove_device(_slow); _slow = nullptr; }
        if (_fast) { spi_bus_remove_device(_fast); _fast = nullptr; }
        if (_ownsBus) { spi_bus_free(hostId()); _ownsBus = false; }
        _initialized = false;
    }

    /* Write one byte. */
    bool SPIWrite(uint8_t value)
    {
        return _initialized && xfer(dev(false), &value, nullptr, 1);
    }

    /* Read one byte by transmitting dummy data. */
    bool SPIRead(uint8_t& value)
    {
        return _initialized && xfer(dev(true), nullptr, &value, 1);
    }

    /* Write multiple bytes. */
    bool SPIWrite(const uint8_t* data, size_t length)
    {
        if (!_initialized || data == nullptr || length == 0) return false;
        return xfer(dev(false), data, nullptr, length);
    }

    /* Read multiple bytes. */
    bool SPIRead(uint8_t* data, size_t length)
    {
        if (!_initialized || data == nullptr || length == 0) return false;
        return xfer(dev(true), nullptr, data, length);
    }

    /* Write a register. */
    bool SPIWriteRegister(uint8_t reg, uint8_t value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {reg, value};
        return xfer(dev(false), tx, nullptr, 2);
    }

    /* Read a register. */
    bool SPIReadRegister(uint8_t reg, uint8_t& value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {reg, 0};
        uint8_t rx[2];
        if (!xfer(dev(true), tx, rx, 2)) return false;
        value = rx[1];
        return true;
    }

    /* Read multiple bytes from a register. */
    bool SPIReadRegister(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (!_initialized || buffer == nullptr || length == 0) return false;
        return readBurst(dev(true), reg, buffer, length);
    }

    /* Write a register (the write flag, bit 7, cleared). */
    bool SPIWriteRegisterMask(uint8_t reg, uint8_t value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {(uint8_t)(reg & 0x7F), value};
        return xfer(dev(false), tx, nullptr, 2);
    }

    /* Read a register with Mask (the read flag, bit 7, set). */
    bool SPIReadRegisterMask(uint8_t reg, uint8_t& value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {(uint8_t)(reg | 0x80), 0};
        uint8_t rx[2];
        if (!xfer(dev(true), tx, rx, 2)) return false;
        value = rx[1];
        return true;
    }

    /* Read multiple bytes from a register with Mask: the IMU's burst. */
    WB_FAST bool SPIReadRegisterMask(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (!_initialized || buffer == nullptr || length == 0) return false;
        return readBurst(dev(true), (uint8_t)(reg | 0x80), buffer, length);
    }

    /*
     * For chips with pauses inside one selection (the PMW3901): the chip select is the caller's - SPISelect(true) pulls it low,
     * SPISelect(false) lets it go - and the bytes go one at a time at the fast clock. A byte that could not be sent reads 0xFF.
     */
    WB_FAST void SPISelect(bool on)
    {
        if (_initialized) gpio_ll_set_level(&GPIO, _cs, on ? 0 : 1);
    }
    WB_FAST uint8_t SPITransferByte(uint8_t value)
    {
        spi_device_handle_t h = _initialized ? dev(true) : nullptr;
        if (!h) return 0xFF;
        spi_transaction_t t = {};
        t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
        t.length = 8;
        t.tx_data[0] = value;
        if (spi_device_polling_transmit(h, &t) != ESP_OK) return 0xFF;
        return t.rx_data[0];
    }

private:
    static constexpr size_t kChunk = 64;                         // the controller's buffer (no DMA)
    static inline const uint8_t kZeros[kChunk] = {};

    spi_host_device_t hostId() const { return _host == SPI_DEVICE_1 ? SPI3_HOST : SPI2_HOST; }
    static bool csOk(uint8_t cs) { return cs != 255 && GPIO_IS_VALID_OUTPUT_GPIO((gpio_num_t)cs); }
    void initCs(uint8_t cs)
    {
        gpio_reset_pin((gpio_num_t)cs);
        gpio_set_level((gpio_num_t)cs, 1);
        gpio_set_direction((gpio_num_t)cs, GPIO_MODE_OUTPUT);
        _cs = cs;
    }

    bool add(uint32_t hz, spi_device_handle_t* out)
    {
        spi_device_interface_config_t dc = {};
        dc.mode = _config.spi_mode & 3;                          // (default 3: the IMUs' mode)
        dc.clock_speed_hz = (int)hz;
        dc.spics_io_num = -1;                                    // the chip select is ours
        dc.queue_size = 1;
        return spi_bus_add_device(hostId(), &dc, out) == ESP_OK;
    }

    // The device for the slow or the fast clock; when the host has no room for both, the other one is given up and this one takes
    // its place (the next use of the other swaps back).
    spi_device_handle_t dev(bool fast)
    {
        spi_device_handle_t& want = fast ? _fast : _slow;
        if (want) return want;
        const uint32_t hz = fast ? _config.bus_clock_fast_hz : _config.bus_clock_slow_hz;
        if (add(hz, &want)) return want;
        spi_device_handle_t& other = fast ? _slow : _fast;
        if (other) { spi_bus_remove_device(other); other = nullptr; }
        if (add(hz, &want)) return want;
        want = nullptr;
        return nullptr;
    }

    // CS low, `n` bytes out (tx, or zeros when null) and in (rx, or dropped when null), CS high.
    WB_FAST bool xfer(spi_device_handle_t h, const uint8_t* tx, uint8_t* rx, size_t n)
    {
        if (!h) return false;
        gpio_ll_set_level(&GPIO, _cs, 0);
        bool ok = true;
        for (size_t off = 0; off < n; off += kChunk) {
            const size_t c = (n - off < kChunk) ? (n - off) : kChunk;
            spi_transaction_t t = {};
            t.length = c * 8;
            t.tx_buffer = tx ? tx + off : kZeros;
            t.rx_buffer = rx ? rx + off : nullptr;
            if (spi_device_polling_transmit(h, &t) != ESP_OK) { ok = false; break; }
        }
        gpio_ll_set_level(&GPIO, _cs, 1);
        return ok;
    }

    // CS low, `first` out and then `len` bytes in (zeros out), CS high. The address and the data go in one full-duplex burst.
    WB_FAST bool readBurst(spi_device_handle_t h, uint8_t first, uint8_t* buffer, size_t len)
    {
        if (!h) return false;
        const size_t total = len + 1;
        gpio_ll_set_level(&GPIO, _cs, 0);
        bool ok = true;
        for (size_t pos = 0; pos < total; pos += kChunk) {
            const size_t c = (total - pos < kChunk) ? (total - pos) : kChunk;
            uint8_t tx[kChunk]; uint8_t rx[kChunk];
            memset(tx, 0, c);
            if (pos == 0) tx[0] = first;
            spi_transaction_t t = {};
            t.length = c * 8;
            t.tx_buffer = tx;
            t.rx_buffer = rx;
            if (spi_device_polling_transmit(h, &t) != ESP_OK) { ok = false; break; }
            for (size_t i = (pos == 0 ? 1 : 0); i < c; i++) buffer[pos + i - 1] = rx[i];
        }
        gpio_ll_set_level(&GPIO, _cs, 1);
        return ok;
    }

    SPIBus_device_e _host = SPI_DEVICE_0;
    SPIBus_config_t _config{};
    spi_device_handle_t _slow = nullptr;
    spi_device_handle_t _fast = nullptr;
    uint32_t _cs = 0;
    bool _initialized = false;
    bool _ownsBus = false;
};
#else
// Everything else: STM32 (STM32duino's SPI library) and the PC test build (the stub's SPIClass).
#include <Arduino.h>
#include <SPI.h>
#include "../../port/gpio.h"

struct SPIBus_config_t
{
    uint8_t ioSckGpio;
    uint8_t ioSdiGpio;   // MOSI: MCU -> device
    uint8_t ioSdoGpio;   // MISO: device -> MCU
    uint8_t ioCsGpio;

    uint32_t bus_clock_slow_hz = 1000000;
    uint32_t bus_clock_fast_hz = 8000000;
    uint8_t spi_mode = 3;            // 0 .. 3 (the IMUs, the barometers and the flow sensor want 3, the nRF24 radio 0)
};

// STM32: the SPI instance (SPI1, SPI2 ...) is the one the pins belong to; the number only tells two buses apart.
enum SPIBus_device_e
{
    SPI_DEVICE_0 = 0,
    SPI_DEVICE_1 = 1,
    SPI_DEVICE_COUNT_MAX
};

class SPIBus {
public:
#if WB_PLATFORM_STM32
    SPIBus(SPIBus_device_e = SPI_DEVICE_0)
        : _spi(PNUM_NOT_DEFINED, PNUM_NOT_DEFINED, PNUM_NOT_DEFINED)
    {
    }
#else
    SPIBus(SPIBus_device_e port = SPI_DEVICE_0)
        : _host(port), _spi((int)port)
    {
    }
#endif

    // The clock of the burst reads (SPIReadRegisterMask with a buffer): the chip's limit, set once the chip is known. Writes and
    // single-register reads keep the slow clock.
    void setFastClock(uint32_t hz) { _config.bus_clock_fast_hz = hz; _fastSettings = SPISettings(hz, MSBFIRST, arduino_mode(_config.spi_mode)); }
    uint32_t fastClock() const { return _config.bus_clock_fast_hz; }
    // No direct register path on this platform: always false, the callers stay on the library.
    bool setDirect(bool on) { (void)on; return false; }
    bool direct() const { return false; }

    bool SPIInit(const SPIBus_config_t& config)
    {
        _config = config;

#if WB_PLATFORM_STM32
        // The three pins must be SCK / MISO / MOSI of the same SPI instance; CS is a plain GPIO driven here.
        if (!port::pin_exists(_config.ioCsGpio)) return false;
        void* sck = pinmap_peripheral((PinName)_config.ioSckGpio, PinMap_SPI_SCLK);
        if (!sck || sck != pinmap_peripheral((PinName)_config.ioSdoGpio, PinMap_SPI_MISO) || sck != pinmap_peripheral((PinName)_config.ioSdiGpio, PinMap_SPI_MOSI)) return false;
        _spi.setSCLK((PinName)_config.ioSckGpio);
        _spi.setMISO((PinName)_config.ioSdoGpio);
        _spi.setMOSI((PinName)_config.ioSdiGpio);
        _spi.begin();
#else
        if (!_spi.begin(
            _config.ioSckGpio,
            _config.ioSdoGpio,  // MISO
            _config.ioSdiGpio,  // MOSI
            _config.ioCsGpio    // CS
        )) return false;
#endif
        _cs = port::apin(_config.ioCsGpio);

        pinMode(_cs, OUTPUT);
        digitalWrite(_cs, HIGH);

        _slowSettings = SPISettings(_config.bus_clock_slow_hz, MSBFIRST, arduino_mode(_config.spi_mode));
        _fastSettings = SPISettings(_config.bus_clock_fast_hz, MSBFIRST, arduino_mode(_config.spi_mode));

        _initialized = true;

        return true;
    }


    // A second device on a bus another SPIBus has started (SPIInit): its own CS pin, the host's SPIClass. The bus pins are not
    // attached again - on the ESP32 a second SPIClass on the same host would take the pins from the first one.
    // The host must outlive this object; both must be used from the same thread (or under one lock).
    bool SPIInitShared(SPIBus& host, uint8_t csGpio)
    {
        if (!host._initialized || !port::pin_exists(csGpio) || csGpio == host._config.ioCsGpio) return false;
        _config = host._config;
        _config.ioCsGpio = csGpio;
        _bus = host._bus;
        _host = host._host;
        _cs = port::apin(csGpio);
        pinMode(_cs, OUTPUT);
        digitalWrite(_cs, HIGH);
        _slowSettings = host._slowSettings;
        _fastSettings = host._fastSettings;
        _initialized = true;
        return true;
    }


    /*
     * Write one byte.
     */
    bool SPIWrite(uint8_t value)
    {
        if (!_initialized) {
            return false;
        }

        _bus->beginTransaction(_slowSettings);

        digitalWrite(_cs, LOW);

        _bus->transfer(value);

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Read one byte by transmitting dummy data.
     */
    bool SPIRead(uint8_t& value)
    {
        if (!_initialized) {
            return false;
        }

        _bus->beginTransaction(_fastSettings);

        digitalWrite(_cs, LOW);

        value = _bus->transfer(0x00);

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Write multiple bytes.
     */
    bool SPIWrite(
        const uint8_t* data,
        size_t length
    )
    {
        if (!_initialized || data == nullptr || length == 0) {
            return false;
        }

        _bus->beginTransaction(_slowSettings);

        digitalWrite(_cs, LOW);

        for (size_t i = 0; i < length; i++) {
            _bus->transfer(data[i]);
        }

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Read multiple bytes.
     */
    bool SPIRead(
        uint8_t* data,
        size_t length
    )
    {
        if (!_initialized || data == nullptr || length == 0) {
            return false;
        }

        _bus->beginTransaction(_fastSettings);

        digitalWrite(_cs, LOW);

        for (size_t i = 0; i < length; i++) {
            data[i] = _bus->transfer(0x00);
        }

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }

    /*
     * Write a register.
     */
    bool SPIWriteRegister(
        uint8_t reg,
        uint8_t value
    )
    {
        if (!_initialized) {
            return false;
        }

        _bus->beginTransaction(_slowSettings);

        digitalWrite(_cs, LOW);

        _bus->transfer(reg);
        _bus->transfer(value);

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Read a register.
     */
    bool SPIReadRegister(
        uint8_t reg,
        uint8_t& value
    )
    {
        if (!_initialized) {
            return false;
        }

        _bus->beginTransaction(_fastSettings);

        digitalWrite(_cs, LOW);

        _bus->transfer(reg);
        value = _bus->transfer(0x00);

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Read multiple bytes from a register.
     */
    bool SPIReadRegister(
        uint8_t reg,
        uint8_t* buffer,
        size_t length
    )
    {
        if (!_initialized || buffer == nullptr || length == 0) {
            return false;
        }

        _bus->beginTransaction(_fastSettings);

        digitalWrite(_cs, LOW);

        _bus->transfer(reg);

        for (size_t i = 0; i < length; i++) {
            buffer[i] = _bus->transfer(0x00);
        }

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }

    /*
     * Write a register.
     */
    bool SPIWriteRegisterMask(
        uint8_t reg,
        uint8_t value
    )
    {
        if (!_initialized) {
            return false;
        }

        _bus->beginTransaction(_slowSettings);

        digitalWrite(_cs, LOW);

        _bus->transfer(reg & 0x7F);
        _bus->transfer(value);

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Read a register with Mask.
     */
    bool SPIReadRegisterMask(
        uint8_t reg,
        uint8_t& value
    )
    {
        if (!_initialized) {
            return false;
        }

        _bus->beginTransaction(_fastSettings);

        digitalWrite(_cs, LOW);

        _bus->transfer(reg | 0x80);
        value = _bus->transfer(0x00);

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }


    /*
     * Read multiple bytes from a register with Mask.
     */
    WB_FAST bool SPIReadRegisterMask(
        uint8_t reg,
        uint8_t* buffer,
        size_t length
    )
    {
        if (!_initialized || buffer == nullptr || length == 0) {
            return false;
        }

        _bus->beginTransaction(_fastSettings);

        digitalWrite(_cs, LOW);

        if (length <= kBurstMax) {
            // One burst: the address and every data byte go through the SPI hardware in a single transfer (about 1 us per
            // byte at 8 MHz). Byte-by-byte calls cost several microseconds each, which was most of an IMU read at 4 kHz.
            uint8_t tx[kBurstMax + 1] = {};
            uint8_t rx[kBurstMax + 1];
            tx[0] = reg | 0x80;
#if WB_PLATFORM_STM32
            _bus->transfer(tx, rx, length + 1);
#else
            _bus->transferBytes(tx, rx, (uint32_t)(length + 1));
#endif
            for (size_t i = 0; i < length; i++) {
                buffer[i] = rx[i + 1];
            }
        } else {
            _bus->transfer(reg | 0x80);

            for (size_t i = 0; i < length; i++) {
                buffer[i] = _bus->transfer(0x00);
            }
        }

        digitalWrite(_cs, HIGH);

        _bus->endTransaction();

        return true;
    }

    /*
     * For chips with pauses inside one selection (the PMW3901): the chip select is the caller's - SPISelect(true) pulls it low,
     * SPISelect(false) lets it go - and the bytes go one at a time at the fast clock.
     */
    void SPISelect(bool on)
    {
        if (!_initialized) return;
        if (on) { _bus->beginTransaction(_fastSettings); digitalWrite(_cs, LOW); }
        else { digitalWrite(_cs, HIGH); _bus->endTransaction(); }
    }
    uint8_t SPITransferByte(uint8_t value)
    {
        return _initialized ? (uint8_t)_bus->transfer(value) : (uint8_t)0xFF;
    }


private:
    static uint8_t arduino_mode(uint8_t m) { switch (m & 3) { case 0: return SPI_MODE0; case 1: return SPI_MODE1; case 2: return SPI_MODE2; default: return SPI_MODE3; } }
    static constexpr size_t kBurstMax = 31;   // address + data fit the SPI hardware buffer (64 bytes) with room to spare
    SPIBus_device_e _host = SPI_DEVICE_0;

    SPIClass _spi;
    SPIClass* _bus = &_spi;    // the bus the transfers go through: our own, or the host's (SPIInitShared)

    SPIBus_config_t _config{};

    SPISettings _slowSettings;
    SPISettings _fastSettings;

    bool _initialized = false;
    uint32_t _cs = 0;          // the CS pin as the core numbers it (port/gpio.h)
};
#endif  // ESP_PLATFORM