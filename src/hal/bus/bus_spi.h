/*
 * This file is part of Windburst Project
 */

#pragma once
#include "../../config/fast_code.h"
#include "../../port/platform.h"

#if WB_PLATFORM_ESP32
// ============================================================================
// ESP32 (ESP-IDF): the SPI controller is driven through the LL layer (hal/spi_ll.h, hal/gpio_ll.h, hal/gdma_ll.h), the way
// Betaflight's bus_spi_esp32.c does it. No spi_master driver: no queues, no locks, no allocations in the flight loop.
//   - The pins go through the GPIO matrix. The clock and the mode are written straight into the controller and remembered per
//     host (two SPIBus objects on one host share that), so a slow write followed by a fast burst read costs only the register
//     writes of the clock change.
//   - A piece of up to 64 bytes: the CPU fills the controller's own buffer, starts it and polls. The wait is bounded (cycle counter).
//   - ESP32-S3 (WB_SPI_ESP_DMA=1): a piece of WB_SPI_DMA_MIN_BYTES or more goes through GDMA, one TX/RX channel pair per host,
//     set up in SPIInit. The DMA buffers and descriptors are static internal RAM owned by this class, so the caller's buffers can
//     be anywhere (flash, PSRAM, unaligned). A transfer longer than WB_SPI_DMA_BUF_BYTES is cut into pieces; the chip select stays
//     low across them. The call still blocks until the transfer is done (the API is synchronous). If the channels cannot be had,
//     the bus runs on the polled path only.
//   - Other targets (ESP32, ESP32-C5): polled path only.
//   - The chip select is driven by hand, low across the whole transfer. The host (SPI2/SPI3) belongs to this class: do not start
//     the same host through the spi_master driver as well. Pins on the GPIO matrix: fine up to about 26 MHz.
//   - Everything on the flight-loop path is WB_FAST. The spi_ll_* helpers are static inline: check in the map file that none of them
//     was emitted out of line into flash (-O2 or higher keeps them inline).
//   - Written against the ESP-IDF 6.1 headers (checked against 5.5.1 as well): spi_ll, gdma_ll, esp_private/gdma.h. Needs 5.3 or newer
//     (PERIPH_RCC_ATOMIC, gdma_new_ahb_channel). The GDMA channel allocation differs between 5.x (one handle per call, sibling_chan) and
//     6.x (TX and RX handle in one call): dmaUp() picks by ESP_IDF_VERSION_MAJOR.
//   - IDF 6.x moved the HAL into esp_hal_* components. If a component of yours lists REQUIRES explicitly, add: esp_hal_gpspi esp_hal_dma
//     esp_hal_gpio esp_driver_dma esp_driver_gpio esp_hw_support soc hal (on 5.x: hal soc esp_hw_support driver esp_driver_gpio).
// ============================================================================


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

    // The clock of the burst reads (and of every read): the chip's limit, set once the chip is known. Writes keep the slow clock.
    // Takes effect at the next transfer.
    void setFastClock(uint32_t hz) { _config.bus_clock_fast_hz = hz; }
    uint32_t fastClock() const { return _config.bus_clock_fast_hz; }
    // No direct register path (the burst read through the controller's registers from the flight loop): always false.
    bool setDirect(bool on) { (void)on; return false; }
    bool direct() const { return false; }

    bool SPIInit(const SPIBus_config_t& config)
    {
        end();
        _config = config;
        if (_host == SPI_DEVICE_1 && SOC_SPI_PERIPH_NUM < 3) return false;
        if (!csOk(_config.ioCsGpio) || !pinOk(_config.ioSckGpio, true) || !pinOk(_config.ioSdiGpio, true) || !pinOk(_config.ioSdoGpio, false)) return false;

        HostState& h = host();
        if (h.hw) return false;                                  // started by another SPIBus: use SPIInitShared() for a second device
        hostUp(h);
        _ownsBus = true;

        _sck = _config.ioSckGpio; _mosi = _config.ioSdiGpio; _miso = _config.ioSdoGpio;
        routeOut(_sck, kSig[hostIdx()][0]);
        routeOut(_mosi, kSig[hostIdx()][1]);
        routeIn(_miso, kSig[hostIdx()][2]);

        initCs(_config.ioCsGpio);
        _initialized = true;
        return true;
    }

    // A second device on a bus another SPIBus has started (SPIInit): its own CS pin, the host's pins, clocks and mode. The host must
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
        return true;
    }

    // Gives the pins, the DMA channels and the controller back when this object started the bus.
    void end()
    {
        if (_ownsBus) {
            HostState& h = host();
#if WB_SPI_ESP_DMA
            dmaDown(h);
#endif
            if (h.hw) {
                const spi_host_device_t id = hostId();
                int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
                spi_ll_enable_bus_clock(id, false);
            }
            h = HostState{};
            gpio_reset_pin((gpio_num_t)_sck);
            gpio_reset_pin((gpio_num_t)_mosi);
            gpio_reset_pin((gpio_num_t)_miso);
            _ownsBus = false;
        }
        _initialized = false;
    }

    /* Write one byte. */
    bool SPIWrite(uint8_t value)
    {
        return _initialized && xfer(false, &value, nullptr, 1);
    }

    /* Read one byte by transmitting dummy data. */
    bool SPIRead(uint8_t& value)
    {
        return _initialized && xfer(true, nullptr, &value, 1);
    }

    /* Write multiple bytes. */
    bool SPIWrite(const uint8_t* data, size_t length)
    {
        if (!_initialized || data == nullptr || length == 0) return false;
        return xfer(false, data, nullptr, length);
    }

    /* Read multiple bytes. */
    bool SPIRead(uint8_t* data, size_t length)
    {
        if (!_initialized || data == nullptr || length == 0) return false;
        return xfer(true, nullptr, data, length);
    }

    /* Write a register. */
    bool SPIWriteRegister(uint8_t reg, uint8_t value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {reg, value};
        return xfer(false, tx, nullptr, 2);
    }

    /* Read a register. */
    bool SPIReadRegister(uint8_t reg, uint8_t& value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {reg, 0};
        uint8_t rx[2];
        if (!xfer(true, tx, rx, 2)) return false;
        value = rx[1];
        return true;
    }

    /* Read multiple bytes from a register. */
    bool SPIReadRegister(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (!_initialized || buffer == nullptr || length == 0) return false;
        return readBurst(reg, buffer, length);
    }

    /* Write a register (the write flag, bit 7, cleared). */
    bool SPIWriteRegisterMask(uint8_t reg, uint8_t value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {(uint8_t)(reg & 0x7F), value};
        return xfer(false, tx, nullptr, 2);
    }

    /* Read a register with Mask (the read flag, bit 7, set). */
    bool SPIReadRegisterMask(uint8_t reg, uint8_t& value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {(uint8_t)(reg | 0x80), 0};
        uint8_t rx[2];
        if (!xfer(true, tx, rx, 2)) return false;
        value = rx[1];
        return true;
    }

    /* Read multiple bytes from a register with Mask: the IMU's burst. */
    WB_FAST bool SPIReadRegisterMask(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (!_initialized || buffer == nullptr || length == 0) return false;
        return readBurst((uint8_t)(reg | 0x80), buffer, length);
    }

    /*
     * For chips with pauses inside one selection (the PMW3901): the chip select is the caller's - SPISelect(true) pulls it low,
     * SPISelect(false) lets it go - and the bytes go one at a time at the fast clock. A byte that could not be sent reads 0xFF.
     */
    WB_FAST void SPISelect(bool on)
    {
        if (!_initialized) return;
        if (on) { configure(host(), _config.bus_clock_fast_hz); csLow(); }
        else csHigh();
    }
    WB_FAST uint8_t SPITransferByte(uint8_t value)
    {
        if (!_initialized) return 0xFF;
        HostState& h = host();
        if (!h.hw) return 0xFF;
        configure(h, _config.bus_clock_fast_hz);
        uint8_t rx = 0xFF;
        if (!pieceFifo(h, &value, -1, &rx, 0, 1)) return 0xFF;
        return rx;
    }

private:
    static constexpr size_t kFifo = 64;                          // the controller's own buffer
    static constexpr size_t kDmaMin = WB_SPI_DMA_MIN_BYTES;
    static constexpr size_t kDmaBuf = WB_SPI_DMA_BUF_BYTES;
    static constexpr uint32_t kApbHz = 80000000;                 // the clock the controller's divider works from
    static constexpr uint32_t kCpuHz = (uint32_t)CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ * 1000000u;
    static constexpr uint32_t kSlackCycles = kCpuHz / 1000;      // 1 ms on top of the wire time before a transfer is given up
    static_assert(kDmaMin >= 1 && kDmaMin <= kFifo + 1, "WB_SPI_DMA_MIN_BYTES: pieces below it must fit the 64-byte buffer");
    static_assert(kDmaBuf % 4 == 0 && kDmaBuf >= kFifo && kDmaBuf <= 4092, "WB_SPI_DMA_BUF_BYTES: multiple of 4, 64 .. 4092");

    // GPIO matrix signals of the two hosts: SCK out, MOSI out, MISO in.
#if defined(CONFIG_IDF_TARGET_ESP32S3)
    static constexpr uint16_t kSig[2][3] = {
        { FSPICLK_OUT_IDX,  FSPID_OUT_IDX,   FSPIQ_IN_IDX  },   // SPI2 (FSPI)
        { SPI3_CLK_OUT_IDX, SPI3_D_OUT_IDX,  SPI3_Q_IN_IDX },   // SPI3
    };
#elif defined(CONFIG_IDF_TARGET_ESP32)
    static constexpr uint16_t kSig[2][3] = {
        { HSPICLK_OUT_IDX, HSPID_OUT_IDX, HSPIQ_IN_IDX },       // SPI2 (HSPI)
        { VSPICLK_OUT_IDX, VSPID_OUT_IDX, VSPIQ_IN_IDX },       // SPI3 (VSPI)
    };
#elif defined(CONFIG_IDF_TARGET_ESP32C5)
    static constexpr uint16_t kSig[2][3] = {                    // only FSPI is a general-purpose master here (SPI_DEVICE_1 is refused)
        { FSPICLK_OUT_IDX, FSPID_OUT_IDX, FSPIQ_IN_IDX },
        { FSPICLK_OUT_IDX, FSPID_OUT_IDX, FSPIQ_IN_IDX },
    };
#else
#error "bus_spi.h: the LL path knows the ESP32, ESP32-S3 and ESP32-C5 only"
#endif

    // What a host (SPI2 or SPI3) holds, shared by every SPIBus on it.
    struct HostState {
        spi_dev_t* hw = nullptr;
        uint32_t hz = 0;                // the clock programmed now
        uint32_t cyclesPerBit = 0;      // CPU cycles per bit at that clock, twice (for the wait limit)
        uint8_t mode = 0xFF;            // the SPI mode programmed now
        uint8_t idx = 0;                // 0 = SPI2, 1 = SPI3
#if WB_SPI_ESP_DMA
        gdma_channel_handle_t txChan = nullptr;
        gdma_channel_handle_t rxChan = nullptr;
        int txCh = -1;
        int rxCh = -1;
        bool dmaReady = false;
#endif
    };
    static HostState s_hosts[2];                                 // defined after the class (HostState's default initializers are not usable inside it)
#if WB_SPI_ESP_DMA
    // Internal RAM (plain .bss), 4-byte aligned. Do not move .bss to PSRAM (CONFIG_SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY): dmaUp()
    // checks it and leaves DMA off if these are not DMA-capable.
    static inline uint8_t s_dmaTx[2][kDmaBuf] __attribute__((aligned(4)));
    static inline uint8_t s_dmaRx[2][kDmaBuf] __attribute__((aligned(4)));
    static inline dma_descriptor_t s_txDesc[2] __attribute__((aligned(4)));
    static inline dma_descriptor_t s_rxDesc[2] __attribute__((aligned(4)));
#endif

    uint8_t hostIdx() const { return _host == SPI_DEVICE_1 ? 1 : 0; }
    spi_host_device_t hostId() const { return _host == SPI_DEVICE_1 ? SPI3_HOST : SPI2_HOST; }
    HostState& host() const { return s_hosts[hostIdx()]; }

    static bool pinOk(uint8_t pin, bool output)
    {
        if (pin >= SOC_GPIO_PIN_COUNT) return false;
        return output ? GPIO_IS_VALID_OUTPUT_GPIO((gpio_num_t)pin) : GPIO_IS_VALID_GPIO((gpio_num_t)pin);
    }
    static bool csOk(uint8_t cs) { return cs != 255 && pinOk(cs, true); }

    void initCs(uint8_t cs)
    {
        gpio_ll_intr_disable(&GPIO, cs);
        if (GPIO_IS_VALID_OUTPUT_GPIO(cs)) {
            gpio_ll_pullup_en(&GPIO, cs);
        }
        gpio_ll_pulldown_dis(&GPIO, cs);
        gpio_ll_input_disable(&GPIO, cs);
        gpio_ll_output_disable(&GPIO, cs);
        esp_rom_gpio_connect_out_signal(cs, SIG_GPIO_OUT_IDX, false, false); // (takes the pin from the RMT / LEDC output: plain GPIO from here on)
        gpio_ll_set_level(&GPIO, cs, 1);
        gpio_ll_output_enable(&GPIO, cs);
        _cs = cs;
    }
    WB_FAST void csLow()  { gpio_ll_set_level(&GPIO, _cs, 0); }
    WB_FAST void csHigh() { gpio_ll_set_level(&GPIO, _cs, 1); }

    static void routeOut(uint8_t pin, uint32_t signal)
    {
        esp_rom_gpio_pad_select_gpio(pin);
        gpio_ll_output_enable(&GPIO, pin);
        esp_rom_gpio_connect_out_signal(pin, signal, false, false);
    }
    static void routeIn(uint8_t pin, uint32_t signal)
    {
        esp_rom_gpio_pad_select_gpio(pin);
        gpio_ll_output_disable(&GPIO, pin);
        gpio_ll_input_enable(&GPIO, pin);
        gpio_ll_pullup_en(&GPIO, pin);                           // a floating MISO reads noise
        esp_rom_gpio_connect_in_signal(pin, signal, false);
    }

    // Clock on, controller reset and set up as a full-duplex master at the slow clock, DMA channels taken.
    void hostUp(HostState& h)
    {
        const spi_host_device_t id = hostId();
        h = HostState{};
        h.idx = hostIdx();
        h.hw = SPI_LL_GET_HW(id);
        int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
        spi_ll_enable_bus_clock(id, true);
        spi_ll_reset_register(id);
        spi_ll_master_init(h.hw);
        h.hw->user.doutdin = 1;
        h.hw->user.usr_miso = 1;
        h.hw->user.usr_mosi = 1;
        configure(h, _config.bus_clock_slow_hz);
        spi_ll_clear_int_stat(h.hw);
#if WB_SPI_ESP_DMA
        dmaUp(h);
#endif
    }

    // The clock and the mode of the host, written only when they differ from what is programmed.
    WB_FAST void configure(HostState& h, uint32_t hz)
    {
        if (hz == 0) hz = 1000000;
        bool apply = false;
        if (h.hz != hz) {
            spi_ll_master_set_clock(h.hw, (int)kApbHz, (int)hz, 128);
            h.hz = hz;
            h.cyclesPerBit = (kCpuHz / hz) * 2 + 1;
            apply = true;
        }
        const uint8_t m = _config.spi_mode & 3;
        if (h.mode != m) {
            spi_ll_master_set_mode(h.hw, m);
            h.mode = m;
            apply = true;
        }
        if (apply) spi_ll_apply_config(h.hw);
    }

    // Wait for the controller to finish `bits` bits; false when it takes far longer than the wire time.
    WB_FAST bool waitDone(const HostState& h, uint32_t bits)
    {
        const uint32_t limit = bits * h.cyclesPerBit + kSlackCycles;
        const uint32_t t0 = esp_cpu_get_cycle_count();
        while (!spi_ll_usr_is_done(h.hw)) {
            if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > limit) return false;
        }
        return true;
    }

    WB_FAST size_t pieceMax(const HostState& h) const
    {
#if WB_SPI_ESP_DMA
        if (h.dmaReady) return kDmaBuf;
#else
        (void)h;
#endif
        return kFifo;
    }

    // One piece on the wire (n bytes, n <= pieceMax): `tx` out (zeros when null), with byte 0 replaced by `head` when head >= 0.
    // What comes back, minus the first `skip` bytes, goes to `rx` (dropped when null).
    WB_FAST bool piece(HostState& h, const uint8_t* tx, int head, uint8_t* rx, size_t skip, size_t n)
    {
#if WB_SPI_ESP_DMA
        if (h.dmaReady && n >= kDmaMin) return pieceDma(h, tx, head, rx, skip, n);
#endif
        return pieceFifo(h, tx, head, rx, skip, n);
    }

    // The CPU path: through the controller's 64-byte buffer. The staging array is word-aligned and a whole number of words
    // long, so the LL's word copies never touch memory outside it.
    WB_FAST bool pieceFifo(HostState& h, const uint8_t* tx, int head, uint8_t* rx, size_t skip, size_t n)
    {
        spi_dev_t* hw = h.hw;
        uint32_t w[kFifo / 4];
        const size_t words = (n + 3) >> 2;
        if (tx) { w[words - 1] = 0; memcpy(w, tx, n); }
        else    { memset(w, 0, words * 4); }
        if (head >= 0) ((uint8_t*)w)[0] = (uint8_t)head;
        const uint32_t bits = (uint32_t)n * 8;

        spi_ll_cpu_tx_fifo_reset(hw);
        spi_ll_cpu_rx_fifo_reset(hw);
        spi_ll_set_mosi_bitlen(hw, bits);
        spi_ll_set_miso_bitlen(hw, bits);
        spi_ll_write_buffer(hw, (const uint8_t*)w, bits);
        spi_ll_apply_config(hw);
        spi_ll_user_start(hw);
        const bool ok = waitDone(h, bits);
        spi_ll_clear_int_stat(hw);
        if (!ok) return false;
        if (rx) {
            spi_ll_read_buffer(hw, (uint8_t*)w, bits);
            memcpy(rx, (const uint8_t*)w + skip, n - skip);
        }
        return true;
    }

#if WB_SPI_ESP_DMA
    // The DMA path: bounce buffers in internal RAM, one TX and one RX descriptor, both channels started, then the controller.
    // Done when the controller has clocked everything out and the RX channel has written everything in (its EOF).
    WB_FAST bool pieceDma(HostState& h, const uint8_t* tx, int head, uint8_t* rx, size_t skip, size_t n)
    {
        spi_dev_t* hw = h.hw;
        gdma_dev_t* g = &GDMA;
        uint8_t* txb = s_dmaTx[h.idx];
        uint8_t* rxb = s_dmaRx[h.idx];
        dma_descriptor_t* td = &s_txDesc[h.idx];
        dma_descriptor_t* rd = &s_rxDesc[h.idx];
        const uint32_t bits = (uint32_t)n * 8;

        if (tx) memcpy(txb, tx, n); else memset(txb, 0, n);
        if (head >= 0) txb[0] = (uint8_t)head;

        td->dw0.size = n;
        td->dw0.length = n;
        td->dw0.suc_eof = 1;
        td->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;
        rd->dw0.size = (n + 3) & ~(size_t)3;                     // the RX descriptor is a whole number of words
        rd->dw0.length = 0;
        rd->dw0.suc_eof = 0;
        rd->dw0.err_eof = 0;
        rd->dw0.owner = DMA_DESCRIPTOR_BUFFER_OWNER_DMA;

        gdma_ll_tx_reset_channel(g, h.txCh);
        gdma_ll_rx_reset_channel(g, h.rxCh);
        spi_ll_dma_tx_fifo_reset(hw);
        spi_ll_dma_rx_fifo_reset(hw);
        spi_ll_set_mosi_bitlen(hw, bits);
        spi_ll_set_miso_bitlen(hw, bits);
        spi_ll_dma_tx_enable(hw, true);
        spi_ll_dma_rx_enable(hw, true);
        gdma_ll_tx_set_desc_addr(g, h.txCh, (uint32_t)(uintptr_t)td);
        gdma_ll_rx_set_desc_addr(g, h.rxCh, (uint32_t)(uintptr_t)rd);
        gdma_ll_rx_clear_interrupt_status(g, h.rxCh, GDMA_LL_EVENT_RX_SUC_EOF);
        __sync_synchronize();                                    // descriptors and buffers visible before the engines start
        gdma_ll_rx_start(g, h.rxCh);
        gdma_ll_tx_start(g, h.txCh);
        spi_ll_apply_config(hw);
        spi_ll_user_start(hw);

        bool ok = waitDone(h, bits);
        if (ok) {
            const uint32_t limit = bits * h.cyclesPerBit + kSlackCycles;
            const uint32_t t0 = esp_cpu_get_cycle_count();
            while (!(g->channel[h.rxCh].in.int_raw.val & GDMA_LL_EVENT_RX_SUC_EOF)) {
                if ((uint32_t)(esp_cpu_get_cycle_count() - t0) > limit) { ok = false; break; }
            }
        }
        gdma_ll_tx_stop(g, h.txCh);
        gdma_ll_rx_stop(g, h.rxCh);
        spi_ll_dma_tx_enable(hw, false);
        spi_ll_dma_rx_enable(hw, false);
        spi_ll_clear_int_stat(hw);
        if (!ok) return false;
        if (rx) memcpy(rx, rxb + skip, n - skip);
        return true;
    }

    // One TX/RX channel pair for this host, connected to its SPI controller. Leaves dmaReady false (polled only) on any failure.
    void dmaUp(HostState& h)
    {
        h.dmaReady = false;
        if (!esp_ptr_dma_capable(s_dmaTx[h.idx]) || !esp_ptr_dma_capable(s_dmaRx[h.idx]) ||
            !esp_ptr_dma_capable(&s_txDesc[h.idx]) || !esp_ptr_dma_capable(&s_rxDesc[h.idx])) return;

        gdma_channel_alloc_config_t cfg = {};
        // 6.x: TX and RX come out of one call, no sibling bookkeeping.
        if (gdma_new_ahb_channel(&cfg, &h.txChan, &h.rxChan) != ESP_OK) { h.txChan = h.rxChan = nullptr; return; }

        gdma_trigger_t trig;
        if (h.idx == 0) trig = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_SPI, 2);
        else            trig = GDMA_MAKE_TRIGGER(GDMA_TRIG_PERIPH_SPI, 3);
        if (gdma_connect(h.txChan, trig) != ESP_OK || gdma_connect(h.rxChan, trig) != ESP_OK ||
            gdma_get_channel_id(h.txChan, &h.txCh) != ESP_OK || gdma_get_channel_id(h.rxChan, &h.rxCh) != ESP_OK) {
            dmaDown(h);
            return;
        }

        // Burst access for the data and the descriptors, as Betaflight does (buffers and descriptors are 4-byte aligned, the RX
        // descriptor is a whole number of words).
        gdma_dev_t* g = &GDMA;
        gdma_ll_tx_enable_data_burst(g, h.txCh, true);
        gdma_ll_tx_enable_descriptor_burst(g, h.txCh, true);
        gdma_ll_rx_enable_data_burst(g, h.rxCh, true);
        gdma_ll_rx_enable_descriptor_burst(g, h.rxCh, true);

        memset(&s_txDesc[h.idx], 0, sizeof(dma_descriptor_t));
        memset(&s_rxDesc[h.idx], 0, sizeof(dma_descriptor_t));
        s_txDesc[h.idx].buffer = s_dmaTx[h.idx];
        s_rxDesc[h.idx].buffer = s_dmaRx[h.idx];
        spi_ll_dma_set_rx_eof_generation(h.hw, true);            // the RX channel's EOF comes with the end of the SPI transaction
        h.dmaReady = true;
    }

    void dmaDown(HostState& h)
    {
        h.dmaReady = false;
        if (h.txChan) { gdma_disconnect(h.txChan); gdma_del_channel(h.txChan); h.txChan = nullptr; }
        if (h.rxChan) { gdma_disconnect(h.rxChan); gdma_del_channel(h.rxChan); h.rxChan = nullptr; }
        h.txCh = h.rxCh = -1;
    }
#endif  // WB_SPI_ESP_DMA

    // CS low, `n` bytes out (tx, or zeros when null) and in (rx, or dropped when null), CS high.
    WB_FAST bool xfer(bool fast, const uint8_t* tx, uint8_t* rx, size_t n)
    {
        HostState& h = host();
        if (!h.hw) return false;
        configure(h, fast ? _config.bus_clock_fast_hz : _config.bus_clock_slow_hz);
        const size_t pmax = pieceMax(h);
        csLow();
        bool ok = true;
        for (size_t off = 0; off < n; off += pmax) {
            const size_t c = (n - off < pmax) ? (n - off) : pmax;
            if (!piece(h, tx ? tx + off : nullptr, -1, rx ? rx + off : nullptr, 0, c)) { ok = false; break; }
        }
        csHigh();
        return ok;
    }

    // CS low, `first` out and then `len` bytes in (zeros out), CS high. The address and the data go in one full-duplex burst:
    // the byte that comes back with the address is dropped.
    WB_FAST bool readBurst(uint8_t first, uint8_t* buffer, size_t len)
    {
        HostState& h = host();
        if (!h.hw) return false;
        configure(h, _config.bus_clock_fast_hz);
        const size_t total = len + 1;
        const size_t pmax = pieceMax(h);
        csLow();
        bool ok = true;
        for (size_t pos = 0; pos < total; pos += pmax) {
            const size_t c = (total - pos < pmax) ? (total - pos) : pmax;
            const bool head = (pos == 0);
            if (!piece(h, nullptr, head ? (int)first : -1, buffer + (head ? 0 : pos - 1), head ? 1 : 0, c)) { ok = false; break; }
        }
        csHigh();
        return ok;
    }

    SPIBus_device_e _host = SPI_DEVICE_0;
    SPIBus_config_t _config{};
    uint32_t _cs = 0;
    uint8_t _sck = 0, _mosi = 0, _miso = 0;
    bool _initialized = false;
    bool _ownsBus = false;
};
inline SPIBus::HostState SPIBus::s_hosts[2];
#else
// ============================================================================
// STM32 (STM32Cube LL, no HAL): the SPI's data register is driven directly, the chip select through the port's BSRR.
//   - The pins, the SPI instance and the clocks of the SPI and of the GPIO ports come from the CubeMX LL project (the config
//     carries the instance, e.g. SPI1, and the CS port/pin). The old ioSck/ioSdi/ioSdo/ioCs numbers are not used here.
//   - CubeMX: the CS pins as GPIO_Output, initial level High. SPIInit() sets the mode, 8 bit, MSB first, soft NSS and the clock.
//   - Polling, byte by byte, no DMA and no interrupts, like the ESP32 version. For F1/F4 (single DR) and for the FIFO
//     families (F7/L4/G4: RXNE after one byte). The H7's SPI (CFG1/CR1.CSTART) is a different peripheral: not covered.
//   - The slow/fast clocks are the baud-rate prescaler, changed between transfers (the nearest divider not above the wanted
//     clock). The bus clock comes from LL_RCC_GetSystemClocksFreq(); define WB_SPI_KERNEL_HZ(spi) to override it.
// ============================================================================
#if defined(SPI_CFG1_MBR)
#error "bus_spi.h: the LL path does not cover the H7's SPI"
#endif

#ifndef WB_SPI_KERNEL_HZ
static inline uint32_t wb_spi_kernel_hz(SPI_TypeDef* s)
{
    LL_RCC_ClocksTypeDef c;
    LL_RCC_GetSystemClocksFreq(&c);
    if (s == SPI1
#if defined(SPI4)
        || s == SPI4
#endif
#if defined(SPI5)
        || s == SPI5
#endif
#if defined(SPI6)
        || s == SPI6
#endif
    ) return c.PCLK2_Frequency;
    return c.PCLK1_Frequency;
}
#define WB_SPI_KERNEL_HZ(s) wb_spi_kernel_hz(s)
#endif

struct SPIBus_config_t
{
    uint8_t ioSckGpio = 255;   // not used with the LL (CubeMX owns the pins)
    uint8_t ioSdiGpio = 255;
    uint8_t ioSdoGpio = 255;
    uint8_t ioCsGpio = 255;

    uint32_t bus_clock_slow_hz = 1000000;
    uint32_t bus_clock_fast_hz = 8000000;
    uint8_t spi_mode = 3;            // 0 .. 3 (the IMUs, the barometers and the flow sensor want 3, the nRF24 radio 0)

    SPI_TypeDef* spi = nullptr;      // SPI1, SPI2 ...
    GPIO_TypeDef* csPort = nullptr;  // e.g. IMU_CS_GPIO_Port
    uint16_t csPin = 0;              // e.g. IMU_CS_Pin (LL_GPIO_PIN_x)
};

enum SPIBus_device_e
{
    SPI_DEVICE_0 = 0,
    SPI_DEVICE_1 = 1,
    SPI_DEVICE_COUNT_MAX
};

class SPIBus {
public:
    SPIBus(SPIBus_device_e = SPI_DEVICE_0) {}

    // The clock of the burst reads (and of every read): the chip's limit, set once the chip is known. Writes keep the slow clock.
    void setFastClock(uint32_t hz)
    {
        _config.bus_clock_fast_hz = hz;
        if (_config.spi) _fastPresc = prescalerFor(hz);
    }
    uint32_t fastClock() const { return _config.bus_clock_fast_hz; }
    bool setDirect(bool on) { (void)on; return false; }
    bool direct() const { return false; }

    bool SPIInit(const SPIBus_config_t& config)
    {
        _config = config;
        SPI_TypeDef* s = _config.spi;
        if (!s || !_config.csPort || !_config.csPin) return false;

        _clk = WB_SPI_KERNEL_HZ(s);
        _slowPresc = prescalerFor(_config.bus_clock_slow_hz);
        _fastPresc = prescalerFor(_config.bus_clock_fast_hz);

        LL_SPI_Disable(s);
        LL_SPI_SetMode(s, LL_SPI_MODE_MASTER);                       // (MSTR + SSI: soft NSS does not fault)
        LL_SPI_SetTransferDirection(s, LL_SPI_FULL_DUPLEX);
        LL_SPI_SetDataWidth(s, LL_SPI_DATAWIDTH_8BIT);
        LL_SPI_SetClockPolarity(s, (_config.spi_mode & 2) ? LL_SPI_POLARITY_HIGH : LL_SPI_POLARITY_LOW);
        LL_SPI_SetClockPhase(s, (_config.spi_mode & 1) ? LL_SPI_PHASE_2EDGE : LL_SPI_PHASE_1EDGE);
        LL_SPI_SetNSSMode(s, LL_SPI_NSS_SOFT);
        LL_SPI_SetTransferBitOrder(s, LL_SPI_MSB_FIRST);
        LL_SPI_SetBaudRatePrescaler(s, _slowPresc);
#if defined(SPI_CR2_FRXTH)
        LL_SPI_SetRxFIFOThreshold(s, LL_SPI_RX_FIFO_TH_QUARTER);     // RXNE after one byte
#endif
        LL_SPI_Enable(s);

        csHigh();
        _initialized = true;
        return true;
    }

    // A second device on a bus another SPIBus has started: its own CS pin, the host's SPI (mode and clocks are the host's).
    // The host must outlive this object; both must be used from the same thread (or under one lock).
    bool SPIInitShared(SPIBus& host, GPIO_TypeDef* csPort, uint16_t csPin)
    {
        if (!host._initialized || !csPort || !csPin) return false;
        if (csPort == host._config.csPort && csPin == host._config.csPin) return false;
        _config = host._config;
        _config.csPort = csPort;
        _config.csPin = csPin;
        _clk = host._clk;
        _slowPresc = host._slowPresc;
        _fastPresc = host._fastPresc;
        csHigh();
        _initialized = true;
        return true;
    }
    // The pin-number form cannot name a port: use the (port, pin) form above.
    bool SPIInitShared(SPIBus& host, uint8_t csGpio) { (void)host; (void)csGpio; return false; }

    void end() { _initialized = false; }

    /* Write one byte. */
    bool SPIWrite(uint8_t value)
    {
        return _initialized && xfer(false, &value, nullptr, 1);
    }

    /* Read one byte by transmitting dummy data. */
    bool SPIRead(uint8_t& value)
    {
        return _initialized && xfer(true, nullptr, &value, 1);
    }

    /* Write multiple bytes. */
    bool SPIWrite(const uint8_t* data, size_t length)
    {
        if (!_initialized || data == nullptr || length == 0) return false;
        return xfer(false, data, nullptr, length);
    }

    /* Read multiple bytes. */
    bool SPIRead(uint8_t* data, size_t length)
    {
        if (!_initialized || data == nullptr || length == 0) return false;
        return xfer(true, nullptr, data, length);
    }

    /* Write a register. */
    bool SPIWriteRegister(uint8_t reg, uint8_t value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {reg, value};
        return xfer(false, tx, nullptr, 2);
    }

    /* Read a register. */
    bool SPIReadRegister(uint8_t reg, uint8_t& value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {reg, 0};
        uint8_t rx[2];
        if (!xfer(true, tx, rx, 2)) return false;
        value = rx[1];
        return true;
    }

    /* Read multiple bytes from a register. */
    bool SPIReadRegister(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (!_initialized || buffer == nullptr || length == 0) return false;
        return readBurst(reg, buffer, length);
    }

    /* Write a register (the write flag, bit 7, cleared). */
    bool SPIWriteRegisterMask(uint8_t reg, uint8_t value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {(uint8_t)(reg & 0x7F), value};
        return xfer(false, tx, nullptr, 2);
    }

    /* Read a register with Mask (the read flag, bit 7, set). */
    bool SPIReadRegisterMask(uint8_t reg, uint8_t& value)
    {
        if (!_initialized) return false;
        const uint8_t tx[2] = {(uint8_t)(reg | 0x80), 0};
        uint8_t rx[2];
        if (!xfer(true, tx, rx, 2)) return false;
        value = rx[1];
        return true;
    }

    /* Read multiple bytes from a register with Mask: the IMU's burst. */
    WB_FAST bool SPIReadRegisterMask(uint8_t reg, uint8_t* buffer, size_t length)
    {
        if (!_initialized || buffer == nullptr || length == 0) return false;
        return readBurst((uint8_t)(reg | 0x80), buffer, length);
    }

    /*
     * For chips with pauses inside one selection (the PMW3901): the chip select is the caller's - SPISelect(true) pulls it low,
     * SPISelect(false) lets it go - and the bytes go one at a time at the fast clock. A byte that could not be sent reads 0xFF.
     */
    WB_FAST void SPISelect(bool on)
    {
        if (!_initialized) return;
        if (on) { setPresc(_fastPresc); csLow(); }
        else { waitIdle(); csHigh(); }
    }
    WB_FAST uint8_t SPITransferByte(uint8_t value)
    {
        if (!_initialized) return 0xFF;
        uint8_t in = 0xFF;
        return txrx(value, in) ? in : (uint8_t)0xFF;
    }

private:
    static constexpr uint32_t kSpin = 200000;                    // the way out of a stuck wait (a byte is some microseconds)

    WB_FAST void csLow()  { LL_GPIO_ResetOutputPin(_config.csPort, _config.csPin); }
    WB_FAST void csHigh() { LL_GPIO_SetOutputPin(_config.csPort, _config.csPin); }

    // The nearest divider (2 .. 256) that keeps the clock at or below `hz`.
    uint32_t prescalerFor(uint32_t hz) const
    {
        const uint32_t kPresc[8] = {
            LL_SPI_BAUDRATEPRESCALER_DIV2,  LL_SPI_BAUDRATEPRESCALER_DIV4,  LL_SPI_BAUDRATEPRESCALER_DIV8,   LL_SPI_BAUDRATEPRESCALER_DIV16,
            LL_SPI_BAUDRATEPRESCALER_DIV32, LL_SPI_BAUDRATEPRESCALER_DIV64, LL_SPI_BAUDRATEPRESCALER_DIV128, LL_SPI_BAUDRATEPRESCALER_DIV256 };
        for (uint32_t i = 0; i < 8; i++) {
            if (_clk / (2u << i) <= hz) return kPresc[i];
        }
        return kPresc[7];
    }

    WB_FAST bool waitIdle()
    {
        uint32_t n = kSpin;
        while (LL_SPI_IsActiveFlag_BSY(_config.spi)) { if (--n == 0) return false; }
        return true;
    }

    // The baud rate can only change with the SPI off. (It is read back from the register, so two devices on one SPI always
    // see the clock that is really set.)
    WB_FAST void setPresc(uint32_t p)
    {
        SPI_TypeDef* s = _config.spi;
        if (LL_SPI_GetBaudRatePrescaler(s) == p) return;
        waitIdle();
        LL_SPI_Disable(s);
        LL_SPI_SetBaudRatePrescaler(s, p);
        LL_SPI_Enable(s);
    }

    // One byte out and the byte that came in with it.
    WB_FAST bool txrx(uint8_t out, uint8_t& in)
    {
        SPI_TypeDef* s = _config.spi;
        uint32_t n = kSpin;
        while (!LL_SPI_IsActiveFlag_TXE(s)) { if (--n == 0) return false; }
        LL_SPI_TransmitData8(s, out);
        n = kSpin;
        while (!LL_SPI_IsActiveFlag_RXNE(s)) { if (--n == 0) return false; }
        in = LL_SPI_ReceiveData8(s);
        return true;
    }

    // After a failed or interrupted transfer: empty the receive side and clear an overrun.
    WB_FAST void recover()
    {
        SPI_TypeDef* s = _config.spi;
        uint32_t n = 8;
        while (LL_SPI_IsActiveFlag_RXNE(s) && n--) (void)LL_SPI_ReceiveData8(s);
        if (LL_SPI_IsActiveFlag_OVR(s)) LL_SPI_ClearFlag_OVR(s);
    }

    // CS low, `n` bytes out (tx, or zeros when null) and in (rx, or dropped when null), CS high.
    WB_FAST bool xfer(bool fast, const uint8_t* tx, uint8_t* rx, size_t n)
    {
        setPresc(fast ? _fastPresc : _slowPresc);
        csLow();
        bool ok = true;
        for (size_t i = 0; i < n; i++) {
            uint8_t in;
            if (!txrx(tx ? tx[i] : (uint8_t)0, in)) { ok = false; break; }
            if (rx) rx[i] = in;
        }
        if (!waitIdle()) ok = false;
        csHigh();
        if (!ok) recover();
        return ok;
    }

    // CS low, `first` out and then `len` bytes in (zeros out), CS high. The address and the data go in one full-duplex burst.
    WB_FAST bool readBurst(uint8_t first, uint8_t* buffer, size_t len)
    {
        setPresc(_fastPresc);
        csLow();
        uint8_t in;
        bool ok = txrx(first, in);
        for (size_t i = 0; ok && i < len; i++) {
            ok = txrx(0, in);
            buffer[i] = in;
        }
        if (!waitIdle()) ok = false;
        csHigh();
        if (!ok) recover();
        return ok;
    }

    SPIBus_config_t _config{};
    uint32_t _clk = 0;
    uint32_t _slowPresc = 0;
    uint32_t _fastPresc = 0;
    bool _initialized = false;
};
#endif  // WB_PLATFORM_ESP32