/*
 * This file is part of Windburst Project
 */

#pragma once

#include "../../config/fast_code.h"
#include "../../port/platform.h"

struct I2CBus_config_t {
    uint8_t ioSdaGpio;
    uint8_t ioSclGpio;
    uint8_t addr;
    uint32_t bus_clock_speed;
#if WB_STM32_LL
    I2C_TypeDef* i2c = nullptr;   // I2C1, I2C2 ... (the pin numbers above are not used)
    uint32_t timing = 0;          // v2 I2C only: the TIMINGR value; 0 keeps the one CubeMX set
#endif
};

enum I2CBus_device_e {
    I2C_DEVICE_0,
    I2C_DEVICE_1,
    I2C_DEVICE_COUNT_MAX
};

#if WB_PLATFORM_ESP32
// WB_I2C_ESP_LL (default 1): the controller is driven through the LL layer. -DWB_I2C_ESP_LL=0 keeps the old class on top of the
// i2c_master driver (esp_driver_i2c), for code that needs I2CGetBusHandle().
#ifndef WB_I2C_ESP_LL
#define WB_I2C_ESP_LL 1
#endif
#if WB_I2C_ESP_LL
// ESP32 (ESP-IDF): the I2C controller driven through the LL layer (hal/i2c_ll.h), polling, no interrupt, no queue, no lock, no
// allocation: the same way bus_spi.h drives the SPI controller. No i2c_master driver, so no per-address handles either: the 7-bit
// address goes straight into the bytes of the transaction, and I2CSetAddress() only changes which one the next call uses.
//   - A register read is ONE hardware run: START, address + register, RESTART, address + read, the bytes (the last one NACKed), STOP.
//     That holds up to 30 bytes out and 32 bytes in (the controller's FIFOs); a longer transfer is cut into runs with the END command
//     (the bus is held between them, no STOP) and the FIFOs are refilled / drained in between. Nothing is lost, it only takes longer.
//   - Every wait is bounded (cycle counter, the wire time of the run plus 3 ms). A NACK gives a false return, a STOP is sent. A stuck
//     bus (timeout, lost arbitration) resets the controller and sets it up again. A device holding SDA low still needs clock pulses
//     by hand. One thread at a time, as before.
//   - The pins are open-drain on the GPIO matrix with the internal pull-ups on (as Wire.begin did; the board's own pull-ups do the real
//     work). The controller belongs to this class: do not start the same port through the i2c_master driver as well.
//   - I2CGetBusHandle() (the driver's bus handle) does not exist in this build. Code that needs it (i2c_master_bus_add_device) builds
//     with -DWB_I2C_ESP_LL=0, which keeps the old driver-based class below.
//   - Written against the ESP-IDF 6.1 headers (checked against the same names on 5.5): hal/i2c_ll.h, hal/i2c_hal.h, hal/i2c_periph.h.
//     Needs 5.3 or newer (PERIPH_RCC_ATOMIC). If a component of yours lists REQUIRES explicitly, add: esp_hal_i2c esp_hal_gpio esp_driver_gpio
//     esp_hw_support soc hal (on 5.x: hal soc esp_hw_support driver).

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
        if ((int)_port >= kPorts) return false;
        if (config.bus_clock_speed < 10000 || config.bus_clock_speed > 1000000) return false;
        uint32_t src = 0;
        if (esp_clk_tree_src_get_freq_hz((soc_module_clk_t)I2C_CLK_SRC_DEFAULT, ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX, &src) != ESP_OK || src == 0) return false;
        _srcHz = src;
        _cyclesPerBit = (kCpuHz / config.bus_clock_speed) * 2 + 1;

        const int port = (int)_port;
        _hw = I2C_LL_GET_HW(port);

        int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
        i2c_ll_enable_bus_clock(port, true);
        i2c_ll_reset_register(port);

        routePin(config.ioSdaGpio, i2c_periph_signal[port].sda_out_sig, i2c_periph_signal[port].sda_in_sig);
        routePin(config.ioSclGpio, i2c_periph_signal[port].scl_out_sig, i2c_periph_signal[port].scl_in_sig);

        _sda = config.ioSdaGpio;
        _scl = config.ioSclGpio;
        configure();
        _up = true;
        return true;
    }

    // Gives the controller and the pins back. Another I2CInit() starts it again.
    void end() {
        if (!_up) return;
        _up = false;
        i2c_ll_disable_intr_mask(_hw, 0xFFFFFFFF);
        i2c_ll_clear_intr_mask(_hw, 0xFFFFFFFF);
        int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
        i2c_ll_enable_controller_clock(_hw, false);
        i2c_ll_enable_bus_clock((int)_port, false);
        _hw = nullptr;
        gpio_reset_pin((gpio_num_t)_sda);
        gpio_reset_pin((gpio_num_t)_scl);
    }

    WB_FAST bool I2CReadRegister(
        uint8_t reg,
        uint8_t* buf,
        uint8_t length
    ) {
        if (buf == nullptr || length == 0) {
            return false;
        }
        return xfer(_addr, &reg, 1, buf, length);
    }

    WB_FAST bool I2CWriteRegister(uint8_t reg, uint8_t value) {
        const uint8_t out[2] = {reg, value};
        return xfer(_addr, out, 2, nullptr, 0);
    }

    // One byte, nothing after it: a command for chips without registers (MS5611).
    WB_FAST bool I2CWriteByte(uint8_t value) {
        return xfer(_addr, &value, 1, nullptr, 0);
    }

    // Select the device address for the next transactions (several sensors on one bus share this object).
    void I2CSetAddress(uint8_t addr) { _addr = addr; }

    // Raw transfers to ANY address, whatever I2CSetAddress() selected (and without changing it): bytes out in one transaction, bytes in
    // in one transaction. For chips with their own register layout (the VL53 lidars, 16-bit register numbers).
    WB_FAST bool I2CTransmit(uint8_t addr, const uint8_t* data, size_t length) {
        if (!data || !length) return false;
        return xfer(addr, data, length, nullptr, 0);
    }
    WB_FAST bool I2CReceive(uint8_t addr, uint8_t* buf, size_t length) {
        if (!buf || !length) return false;
        return xfer(addr, nullptr, 0, buf, length);
    }

    I2CBus_device_e I2CGetPort() {
        return _port;
    }

    // Diagnostics: the result of the last transfer (0 ok, 1 NACK, 2 bus error / timeout / short read, 3 bus busy, 5 not initialised),
    // and the levels of the two lines (bit 0 SDA, bit 1 SCL): both 1 when the bus is idle with its pull-ups; a 0 is a short or a stuck device.
    uint8_t I2CLastError() const { return _lastErr; }
    uint8_t I2CLineLevels() const { return _up ? (uint8_t)((gpio_ll_get_level(&GPIO, _sda) ? 1 : 0) | (gpio_ll_get_level(&GPIO, _scl) ? 2 : 0)) : 0; }

private:
#if defined(SOC_HP_I2C_NUM)
    static constexpr int kPorts = SOC_HP_I2C_NUM;                // (the LP I2C of the C5 / C6 is not driven by this class)
#else
    static constexpr int kPorts = SOC_I2C_NUM;
#endif
    static constexpr uint32_t kFifo = I2C_LL_FIFO_LEN;           // 32: both the TX and the RX FIFO
    static constexpr uint32_t kCpuHz = (uint32_t)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000u;
    static constexpr uint32_t kSlackCycles = kCpuHz / 1000 * 3;  // 3 ms on top of the wire time before a run is given up
    static constexpr uint32_t kSclTimeoutUs = 2000;              // the controller's own limit for a device that stretches SCL
    static_assert(kFifo >= 8 && I2C_LL_CMD_REG_NUM >= 8, "the run needs 7 command registers and a FIFO of a few bytes");

    enum Result : uint8_t { kOk = 0, kNack, kBus };

    // Pins on the GPIO matrix, open drain, pulled up.
    static void routePin(uint8_t pin, uint32_t sigOut, uint32_t sigIn)
    {
        esp_rom_gpio_pad_select_gpio(pin);
        gpio_ll_set_level(&GPIO, pin, 1);                        // released before the output is enabled: no glitch on the bus
        gpio_ll_output_enable(&GPIO, pin);                       // as Betaflight's bus_i2c_esp32.c: the pin must be able to drive low
        gpio_ll_input_enable(&GPIO, pin);
        gpio_ll_od_enable(&GPIO, pin);
        gpio_ll_pulldown_dis(&GPIO, pin);
        gpio_ll_pullup_en(&GPIO, pin);
        esp_rom_gpio_connect_out_signal(pin, sigOut, false, false);
        esp_rom_gpio_connect_in_signal(pin, sigIn, false);
    }

    // Controller reset and set up as a master at the configured clock (also the way back from a stuck bus).
    void configure()
    {
        i2c_ll_set_mode(_hw, I2C_BUS_MODE_MASTER);
        i2c_ll_enable_pins_open_drain(_hw, true);                // (set explicitly, as Betaflight does)
        i2c_ll_enable_arbitration(_hw, true);
        i2c_ll_set_source_clk(_hw, I2C_CLK_SRC_DEFAULT);
        i2c_ll_enable_controller_clock(_hw, true);

        i2c_hal_clk_config_t clkConfig;
        i2c_ll_master_cal_bus_clk(_srcHz, _config.bus_clock_speed, &clkConfig);
        i2c_ll_master_set_bus_timing(_hw, &clkConfig);
        i2c_ll_master_set_fractional_divider(_hw, 0, 0);

        i2c_ll_master_set_filter(_hw, 7);                        // glitch filter, as the driver's default config
        i2c_ll_enable_fifo_mode(_hw, true);

        i2c_ll_disable_intr_mask(_hw, 0xFFFFFFFF);
        i2c_ll_clear_intr_mask(_hw, 0xFFFFFFFF);

        i2c_ll_txfifo_rst(_hw);
        i2c_ll_rxfifo_rst(_hw);

        i2c_ll_update(_hw);
    }

    static WB_FAST i2c_ll_hw_cmd_t cmdOf(uint8_t op, uint8_t n = 0, bool ackCheck = false, uint8_t ackVal = 0)
    {
        i2c_ll_hw_cmd_t c;
        c.val = 0;
        c.op_code = op;
        c.byte_num = n;
        c.ack_en = ackCheck;                                     // a write: check that the device ACKs
        c.ack_exp = 0;
        c.ack_val = ackVal;                                      // a read: 0 = ACK the byte, 1 = NACK it (the last one)
        return c;
    }

    // Start the run that is loaded (commands and FIFO) and wait for its end: the STOP when `stop`, else the END command.
    WB_FAST Result run(bool stop, uint32_t wireBits, uint32_t cmdIdx)
    {
        i2c_ll_update(_hw);
        i2c_ll_start_trans(_hw);

        const uint32_t limit = wireBits * _cyclesPerBit + kSlackCycles;
        const uint32_t t0 = esp_cpu_get_cycle_count();
        // The RAW status (int_raw), as Betaflight's bus_i2c_esp32.c does: it shows the events whatever the interrupt mask is, so no
        // interrupt has to be enabled (i2c_ll_get_intr_mask would read the masked one, int_status, and stay 0 with every bit masked).
        const uint32_t doneBit = stop ? (uint32_t)I2C_LL_INTR_MST_COMPLETE : (uint32_t)I2C_LL_INTR_END_DETECT;
        while (!i2c_ll_master_is_cmd_done(_hw, cmdIdx) /* wait */) {
            const uint32_t st = _hw->int_raw.val;
            if (st & I2C_LL_INTR_ARBITRATION) return kBus;
            if (st & I2C_LL_INTR_NACK) return kNack;
            if (st & I2C_LL_INTR_TIMEOUT) return kBus;
            if (st & doneBit) return kOk;
            if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > limit) return kBus;
        }
        return kOk;
    }

    // After a NACK the controller stops where it was: end the transaction with a STOP of our own, then bring its state machine and
    // FIFOs back to idle (without that, the transfer that follows a NACK on the address byte - a probe of an empty address - fails too).
    WB_FAST void abortWithStop()
    {
        i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_STOP), 0);
        run(true, 40, 0);                                           // (whatever it reports: the bus has seen its STOP, the controller is reset next)
        busFree();
        recover();                                               // the controller is left half-way by the NACK: a full reset, as at the start
    }

    // A bus that does not answer, or a NACK: the master state machine and all the registers of the controller are reset, then it is set up
    // again (the pins stay routed).
    void recover()
    {
        int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
        i2c_ll_master_fsm_rst(_hw);
        i2c_ll_reset_register((int)_port);
        configure();
    }

    // The bus is idle again (the controller's own flag), bounded by the 3 ms of slack.
    WB_FAST bool busFree()
    {
        const uint32_t t0 = esp_cpu_get_cycle_count();
        while (i2c_ll_is_bus_busy(_hw)) {
            if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > kSlackCycles) return false;
        }
        return true;
    }

    // The common case, the way Betaflight's bus_i2c_esp32.c does it: ONE run with the whole transaction loaded at once (TX FIFO first,
    // then the commands): START, addr+W, out..., [RESTART, addr+R, in...], STOP. Up to kFifo-2 bytes out and kFifo in.
    WB_FAST bool xferOne(uint8_t addr, const uint8_t* out, size_t nOut, uint8_t* in, size_t nIn)
    {
        i2c_ll_txfifo_rst(_hw);
        i2c_ll_rxfifo_rst(_hw);
        i2c_ll_clear_intr_mask(_hw, 0xFFFFFFFF);

        uint8_t tx[kFifo];
        uint32_t tn = 0, ci = 0, bits = 10;
        if (nOut) {
            tx[tn++] = (uint8_t)(addr << 1);
            memcpy(tx + tn, out, nOut);
            tn += (uint32_t)nOut;
            i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_RESTART), ci++);
            i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_WRITE, (uint8_t)tn, true), ci++);
            bits += tn * 9;
        }
        if (nIn) {
            tx[tn++] = (uint8_t)((addr << 1) | 1);
            i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_RESTART), ci++);
            i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_WRITE, 1, true), ci++);
            if (nIn > 1) i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_READ, (uint8_t)(nIn - 1), false, 0), ci++);
            i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_READ, 1, false, 1), ci++);      // the last byte is NACKed
            bits += 9 + (uint32_t)nIn * 9;
        }
        i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_STOP), ci++);
        i2c_ll_write_txfifo(_hw, tx, (uint8_t)tn);

        const Result r = run(true, bits, ci - 1);
        if (r != kOk) return fail(r);
        if (nIn) {
            uint32_t got = 0;
            i2c_ll_get_rxfifo_cnt(_hw, &got);
            if (got != nIn) { _lastErr = 2; recover(); return false; }
            i2c_ll_read_rxfifo(_hw, in, (uint8_t)nIn);
        }
        _lastErr = 0;
        return true;
    }

    // `nOut` bytes out, then (after a RESTART) `nIn` bytes in, to the device `addr`. Either may be 0, not both.
    WB_FAST bool xfer(uint8_t addr, const uint8_t* out, size_t nOut, uint8_t* in, size_t nIn)
    {
        if (!_up) { _lastErr = 5; return false; }
        if (!busFree()) { _lastErr = 3; recover(); return false; }
        if (nOut <= kFifo - 2 && nIn <= kFifo) return xferOne(addr, out, nOut, in, nIn);   // what fits in one run
        
        i2c_ll_txfifo_rst(_hw);
        i2c_ll_rxfifo_rst(_hw);
        i2c_ll_clear_intr_mask(_hw, 0xFFFFFFFF);

        size_t wo = 0, ro = 0;
        bool wStarted = false, rStarted = false;
        for (;;) {
            uint8_t tx[kFifo];
            uint32_t tn = 0;                                     // bytes in this run's TX FIFO
            uint32_t ci = 0;                                     // command registers used
            uint32_t bits = 10;                                  // wire time of the run in bits (start + stop and some)
            if (wo < nOut) {
                if (!wStarted) {
                    i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_RESTART), ci++);
                    tx[tn++] = (uint8_t)(addr << 1);
                    wStarted = true;
                }
                const size_t k = (nOut - wo < kFifo - tn) ? (nOut - wo) : (kFifo - tn);
                memcpy(tx + tn, out + wo, k);
                tn += (uint32_t)k;
                wo += k;
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_WRITE, (uint8_t)tn, true), ci++);
                bits += tn * 9;
                if (wo < nOut || (nIn && tn + 1 > kFifo)) {      // more to write, or no room for the read address: hold the bus (END)
                    i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_END), ci++);
                    i2c_ll_write_txfifo(_hw, tx, (uint8_t)tn);
                    const Result r = run(false, bits, ci - 1);
                    if (r != kOk) return fail(r);
                    continue;
                }
                if (!nIn) {                                      // a write and nothing after it
                    i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_STOP), ci++);
                    i2c_ll_write_txfifo(_hw, tx, (uint8_t)tn);
                    const Result r = run(true, bits, ci - 1);
                    return r == kOk ? true : fail(r);
                }
            }
            // the read: RESTART, the address with the read bit, the bytes
            if (!rStarted) {
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_RESTART), ci++);
                tx[tn++] = (uint8_t)((addr << 1) | 1);
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_WRITE, 1, true), ci++);
                bits += 9;
                rStarted = true;
            }
            const size_t remaining = nIn - ro;
            const size_t k = (remaining < kFifo) ? remaining : kFifo;
            const bool last = (k == remaining);
            if (last) {
                if (k > 1) i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_READ, (uint8_t)(k - 1), false, 0), ci++);
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_READ, 1, false, 1), ci++);   // the last byte is NACKed
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_STOP), ci++);
            } else {
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_READ, (uint8_t)k, false, 0), ci++);
                i2c_ll_master_write_cmd_reg(_hw, cmdOf(I2C_LL_CMD_END), ci++);
            }
            bits += (uint32_t)k * 9;
            if (tn) i2c_ll_write_txfifo(_hw, tx, (uint8_t)tn);
            const Result r = run(last, bits, ci - 1);
            if (r != kOk) return fail(r);
            uint32_t got = 0;
            i2c_ll_get_rxfifo_cnt(_hw, &got);
            if (got != k) { recover(); return false; }
            i2c_ll_read_rxfifo(_hw, in + ro, (uint8_t)k);
            ro += k;
            if (last) return true;
        }
    }

    WB_FAST bool fail(Result r)
    {
        _lastErr = (r == kNack) ? 1 : 2;
        if (r == kNack) abortWithStop(); else recover();
        return false;
    }

    i2c_dev_t* _hw = nullptr;
    uint32_t _cyclesPerBit = 0;
    uint32_t _srcHz = 0;                                         // the frequency of the controller's source clock (the bit timing is computed from it)
    bool _up = false;
    uint8_t _lastErr = 0;
    uint8_t _sda = 0, _scl = 0;
    I2CBus_config_t _config{};
    uint8_t _addr = 0;
    I2CBus_device_e _port;
};
#else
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
#endif  // WB_I2C_ESP_LL
#elif WB_PLATFORM_STM32
// STM32 (STM32Cube LL, no HAL): the I2C master driven through the LL flags, polling, no interrupts, no DMA.
// The pins, the I2C instance and the clocks come from the CubeMX LL project; the config carries the instance (I2C1 ...).
// This class keeps the 7-bit address, as Wire did.
//   - F1/F4/L1 (I2C_CCR_CCR, the old I2C): the bus clock is set from the config (standard/fast mode, duty 2). The master
//     receive sequences for 1, 2 and 3 or more bytes follow the reference manual.
//   - F0/F3/F7/G4/L4/H7 (I2C_CR2_NBYTES): the timing register is CubeMX's; the clock of the config is ignored unless the config's
//     `timing` is not 0 (the TIMINGR value, then written with LL_I2C_SetTiming). A transfer is at most 255 bytes.
//   - A wait that does not finish (a stuck bus), or a lost bus, switches the peripheral off and on again, so that the next
//     transfer has a chance. A NACK is only a false return. A device holding SDA low still needs clock pulses by hand.
class I2CBus {
public:
    I2CBus(I2CBus_device_e port)
        : _port(port) {}
    I2CBus(const I2CBus&) = delete;
    I2CBus& operator=(const I2CBus&) = delete;

    bool I2CInit(const I2CBus_config_t& config) {
        _config = config;
        _addr = config.addr;
        _i = config.i2c;
        if (!_i) return false;
        LL_I2C_Disable(_i);
#if defined(I2C_CR2_NBYTES)
        if (config.timing) LL_I2C_SetTiming(_i, config.timing);
#else
        LL_RCC_ClocksTypeDef c;
        LL_RCC_GetSystemClocksFreq(&c);
        LL_I2C_ConfigSpeed(_i, c.PCLK1_Frequency, config.bus_clock_speed, LL_I2C_DUTYCYCLE_2);
#endif
        LL_I2C_Enable(_i);
        return true;
    }

    bool I2CReadRegister(
        uint8_t reg,
        uint8_t* buf,
        uint8_t length
    ) {
        if (!_i || buf == nullptr || length == 0) {
            return false;
        }
        return xfer(_addr, &reg, 1, buf, length);
    }

    bool I2CWriteRegister(uint8_t reg, uint8_t value) {
        if (!_i) return false;
        const uint8_t out[2] = {reg, value};
        return xfer(_addr, out, 2, nullptr, 0);
    }

    // One byte, nothing after it: a command for chips without registers (MS5611).
    bool I2CWriteByte(uint8_t value) {
        if (!_i) return false;
        return xfer(_addr, &value, 1, nullptr, 0);
    }

    // Select the device address for the next transactions (several sensors on one bus share this object).
    void I2CSetAddress(uint8_t addr) { _addr = addr; }

    // Raw transfers to ANY address, whatever I2CSetAddress() selected (and without changing it): bytes out in one transaction, bytes in
    // in one transaction. For chips with their own register layout (the VL53 lidars, 16-bit register numbers).
    bool I2CTransmit(uint8_t addr, const uint8_t* data, size_t length) {
        if (!_i || !data || !length || length > 255) return false;
        return xfer(addr, data, length, nullptr, 0);
    }
    bool I2CReceive(uint8_t addr, uint8_t* buf, size_t length) {
        if (!_i || !buf || !length || length > 255) return false;
        return xfer(addr, nullptr, 0, buf, length);
    }

    // The I2C instance, for code that drives its own device on this bus. There is no TwoWire here.
    I2C_TypeDef* I2CGetInstance() { return _i; }

    I2CBus_device_e I2CGetPort() {
        return _port;
    }

private:
    static constexpr uint32_t kSpin = 300000;                    // the way out of a stuck wait

    // Wait for `cond`; a wait that runs out gives the peripheral a reset and the transfer up.
#define WB_I2C_WAIT(cond) do { uint32_t n_ = kSpin; while (!(cond)) { if (--n_ == 0) return fail(); } } while (0)

    bool fail() {
#if !defined(I2C_CR2_NBYTES)
        LL_I2C_GenerateStopCondition(_i);
#endif
        LL_I2C_Disable(_i);
        LL_I2C_Enable(_i);
        return false;
    }

#if defined(I2C_CR2_NBYTES)
    // ---- the I2C with the timing register (v2) ----
    // A NACK: the flags are cleared and, when the transfer was not ending by itself, the bus is released.
    bool nack(bool needStop) {
        LL_I2C_ClearFlag_NACK(_i);
        if (needStop) LL_I2C_GenerateStopCondition(_i);
        uint32_t n = kSpin;
        while (!LL_I2C_IsActiveFlag_STOP(_i)) { if (--n == 0) return fail(); }
        LL_I2C_ClearFlag_STOP(_i);
        LL_I2C_ClearFlag_TXE(_i);                                // (flush a byte that was not sent)
        return false;
    }

    // `nOut` bytes out (0 .. 255), then, after a repeated start, `nIn` bytes in (0 .. 255).
    bool xfer(uint8_t addr, const uint8_t* out, size_t nOut, uint8_t* in, size_t nIn) {
        const uint32_t a = (uint32_t)addr << 1;
        if (nOut) {
            LL_I2C_HandleTransfer(_i, a, LL_I2C_ADDRSLAVE_7BIT, nOut,
                                  nIn ? LL_I2C_MODE_SOFTEND : LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_WRITE);
            for (size_t k = 0; k < nOut; k++) {
                WB_I2C_WAIT(LL_I2C_IsActiveFlag_TXIS(_i) || LL_I2C_IsActiveFlag_NACK(_i));
                if (LL_I2C_IsActiveFlag_NACK(_i)) return nack(nIn != 0);
                LL_I2C_TransmitData8(_i, out[k]);
            }
            if (nIn) {
                WB_I2C_WAIT(LL_I2C_IsActiveFlag_TC(_i) || LL_I2C_IsActiveFlag_NACK(_i));
                if (LL_I2C_IsActiveFlag_NACK(_i)) return nack(true);
            }
        }
        if (nIn) {
            LL_I2C_HandleTransfer(_i, a, LL_I2C_ADDRSLAVE_7BIT, nIn, LL_I2C_MODE_AUTOEND, LL_I2C_GENERATE_START_READ);
            for (size_t k = 0; k < nIn; k++) {
                WB_I2C_WAIT(LL_I2C_IsActiveFlag_RXNE(_i) || LL_I2C_IsActiveFlag_NACK(_i));
                if (LL_I2C_IsActiveFlag_NACK(_i)) return nack(false);
                in[k] = LL_I2C_ReceiveData8(_i);
            }
        }
        // the stop (or the NACK that ended the transfer)
        WB_I2C_WAIT(LL_I2C_IsActiveFlag_STOP(_i) || LL_I2C_IsActiveFlag_NACK(_i));
        if (LL_I2C_IsActiveFlag_NACK(_i)) return nack(false);
        LL_I2C_ClearFlag_STOP(_i);
        return true;
    }
#else
    // ---- the old I2C (v1: SB / ADDR / TXE / BTF / RXNE) ----
    // A NACK (AF): the flag is cleared and the bus released.
    bool nack() {
        LL_I2C_ClearFlag_AF(_i);
        LL_I2C_GenerateStopCondition(_i);
        return false;
    }

    // START, the address (8 bit, read flag included) and ADDR (not cleared here).
    bool start(uint8_t addr8) {
        LL_I2C_GenerateStartCondition(_i);
        WB_I2C_WAIT(LL_I2C_IsActiveFlag_SB(_i));
        LL_I2C_TransmitData8(_i, addr8);
        WB_I2C_WAIT(LL_I2C_IsActiveFlag_ADDR(_i) || LL_I2C_IsActiveFlag_AF(_i));
        return !LL_I2C_IsActiveFlag_AF(_i);
    }

    bool readPhase(uint8_t addr, uint8_t* in, size_t n) {
        LL_I2C_AcknowledgeNextData(_i, LL_I2C_ACK);
        if (n == 2) LL_I2C_EnableBitPOS(_i); else LL_I2C_DisableBitPOS(_i);
        if (!start((uint8_t)((addr << 1) | 1))) return nack();
        if (n == 1) {
            uint32_t pm = __get_PRIMASK(); __disable_irq();      // NACK, ADDR and STOP must follow one another closely
            LL_I2C_AcknowledgeNextData(_i, LL_I2C_NACK);
            LL_I2C_ClearFlag_ADDR(_i);
            LL_I2C_GenerateStopCondition(_i);
            __set_PRIMASK(pm);
            WB_I2C_WAIT(LL_I2C_IsActiveFlag_RXNE(_i));
            in[0] = LL_I2C_ReceiveData8(_i);
        } else if (n == 2) {
            uint32_t pm = __get_PRIMASK(); __disable_irq();
            LL_I2C_AcknowledgeNextData(_i, LL_I2C_NACK);
            LL_I2C_ClearFlag_ADDR(_i);
            __set_PRIMASK(pm);
            WB_I2C_WAIT(LL_I2C_IsActiveFlag_BTF(_i));
            LL_I2C_GenerateStopCondition(_i);
            in[0] = LL_I2C_ReceiveData8(_i);
            in[1] = LL_I2C_ReceiveData8(_i);
            LL_I2C_DisableBitPOS(_i);
        } else {
            LL_I2C_ClearFlag_ADDR(_i);
            size_t k = 0;
            for (; k + 3 < n; k++) {                              // all but the last three bytes
                WB_I2C_WAIT(LL_I2C_IsActiveFlag_RXNE(_i));
                in[k] = LL_I2C_ReceiveData8(_i);
            }
            WB_I2C_WAIT(LL_I2C_IsActiveFlag_BTF(_i));            // byte n-2 in DR, n-1 in the shift register
            LL_I2C_AcknowledgeNextData(_i, LL_I2C_NACK);
            in[n - 3] = LL_I2C_ReceiveData8(_i);
            WB_I2C_WAIT(LL_I2C_IsActiveFlag_BTF(_i));
            LL_I2C_GenerateStopCondition(_i);
            in[n - 2] = LL_I2C_ReceiveData8(_i);
            WB_I2C_WAIT(LL_I2C_IsActiveFlag_RXNE(_i));
            in[n - 1] = LL_I2C_ReceiveData8(_i);
        }
        LL_I2C_AcknowledgeNextData(_i, LL_I2C_ACK);
        return true;
    }

    bool xfer(uint8_t addr, const uint8_t* out, size_t nOut, uint8_t* in, size_t nIn) {
        if (nOut) {
            LL_I2C_AcknowledgeNextData(_i, LL_I2C_ACK);
            LL_I2C_DisableBitPOS(_i);
            if (!start((uint8_t)(addr << 1))) return nack();
            LL_I2C_ClearFlag_ADDR(_i);
            for (size_t k = 0; k < nOut; k++) {
                WB_I2C_WAIT(LL_I2C_IsActiveFlag_TXE(_i) || LL_I2C_IsActiveFlag_AF(_i));
                if (LL_I2C_IsActiveFlag_AF(_i)) return nack();
                LL_I2C_TransmitData8(_i, out[k]);
            }
            WB_I2C_WAIT(LL_I2C_IsActiveFlag_BTF(_i) || LL_I2C_IsActiveFlag_AF(_i));
            if (LL_I2C_IsActiveFlag_AF(_i)) return nack();
            if (!nIn) { LL_I2C_GenerateStopCondition(_i); return true; }
        }
        return readPhase(addr, in, nIn);
    }
#endif
#undef WB_I2C_WAIT

    I2C_TypeDef* _i = nullptr;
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