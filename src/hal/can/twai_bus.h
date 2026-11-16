/*
 * This file is part of Windburst Project
 *
 * ESP-IDF 6.1 low-level TWAI implementation (hal/twai_ll.h + GPIO matrix + own interrupt).
 * No esp_driver_twai / twai_node_* calls.
 *
 * - The ESP32-S3 controller has ONE hardware TX buffer. TX frames wait in a
 *   software ring (kTxSlots deep); the ISR loads the next one when the buffer frees.
 * - RX is drained from the 64-byte hardware FIFO in the ISR into a lock-free
 *   single-producer/single-consumer ring (kRxQueueDepth frames), read by receive().
 * - Bus-Off: the ISR notes the transition; service() (task context) requests
 *   recovery once by leaving reset mode; the ISR sees BS clear, restarts TX.
 * - The ISR runs from IRAM (WB_TWAI_ISR_IN_IRAM, default 1) and uses no FreeRTOS
 *   queue API, only a spinlock critical section.
 */

#pragma once

#include "can_port.h"
#include "../../port/platform.h"

#if WB_PLATFORM_ESP32 && defined(SOC_TWAI_SUPPORTED) && SOC_TWAI_SUPPORTED

#define WB_HAS_TWAI 1

#ifndef GPIO_MATRIX_CONST_ONE_INPUT
#define GPIO_MATRIX_CONST_ONE_INPUT 0x38  // ESP32-S3: constant 1 input of the GPIO matrix
#endif

#ifndef WB_TWAI_ISR_IN_IRAM
#define WB_TWAI_ISR_IN_IRAM 1
#endif
#if WB_TWAI_ISR_IN_IRAM
#define WB_TWAI_ISR_ATTR WB_FAST
#define WB_TWAI_INTR_FLAGS (ESP_INTR_FLAG_LOWMED | ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_INTRDISABLED)
#else
#define WB_TWAI_ISR_ATTR
#define WB_TWAI_INTR_FLAGS (ESP_INTR_FLAG_LOWMED | ESP_INTR_FLAG_INTRDISABLED)
#endif

class TwaiBus : public CanPort {
public:
    static constexpr uint8_t  kTxSlots       = 5;
    static constexpr uint32_t kRxQueueDepth  = 16;   // power of two
    static constexpr uint32_t kServicePeriod = 20;

    TwaiBus() = default;

    ~TwaiBus() {
        stop();
    }

    // CanPort interface
    bool start(uint8_t tx_pin, uint8_t rx_pin, uint32_t bitrate) override {
        // Allow a clean restart if start() is called more than once.
        stop();

        why_ = "";
        state_ = OFF;
        tec_ = 0;
        rec_ = 0;
        bus_offs_ = 0;
        rx_dropped_ = 0;
        check_ms_ = 0;

        if (s_busy_) {
            why_ = "TWAI controller already in use";
            state_ = FAILED;
            return false;
        }

        const uint64_t valid = SOC_GPIO_VALID_GPIO_MASK;
        if (tx_pin >= 64 || rx_pin >= 64 ||
            !((valid >> tx_pin) & 1) || !((valid >> rx_pin) & 1)) {
            why_ = "invalid TWAI pin";
            state_ = FAILED;
            return false;
        }

        const twai_clock_source_t clk = TWAI_CLK_SRC_DEFAULT;
        uint32_t src_hz = 0;
        if (esp_clk_tree_src_get_freq_hz(static_cast<soc_module_clk_t>(clk),
                                         ESP_CLK_TREE_SRC_FREQ_PRECISION_APPROX,
                                         &src_hz) != ESP_OK || src_hz == 0) {
            why_ = "TWAI clock frequency unavailable";
            state_ = FAILED;
            return false;
        }

        Timing tm = {};
        if (!makeTiming(bitrate, src_hz, tm)) {
            why_ = "unsupported TWAI bitrate";
            state_ = FAILED;
            return false;
        }

        s_busy_ = true;
        owner_ = true;
        resetQueues();

#ifdef CONFIG_PM_ENABLE
        if (esp_pm_lock_create(ESP_PM_APB_FREQ_MAX, 0, "TWAI0", &pm_lock_) != ESP_OK) {
            failStart("TWAI power lock creation failed");
            return false;
        }
        esp_pm_lock_acquire(pm_lock_);
#endif

        if (esp_clk_tree_enable_src(static_cast<soc_module_clk_t>(clk), true) != ESP_OK) {
            failStart("TWAI clock source enable failed");
            return false;
        }
        clk_src_on_ = true;

        PERIPH_RCC_ATOMIC() {
            twai_ll_set_clock_source(0, clk);
        }
        PERIPH_RCC_ATOMIC() {
            twai_ll_enable_bus_clock(0, true);
            twai_ll_reset_register(0);
        }
        PERIPH_RCC_ATOMIC() {
            twai_ll_enable_clock(0, true);
        }
        bus_on_ = true;

        twai_dev_t* hw = TWAI_LL_GET_HW(0);
        twai_ll_enter_reset_mode(hw);
        if (!twai_ll_is_in_reset_mode(hw)) {
            failStart("TWAI controller did not enter reset mode");
            return false;
        }

        twai_ll_set_mode(hw, true, false, false);          // listen-only freezes REC until start
        twai_ll_set_acc_filter(hw, 0, 0xFFFFFFFF, true);   // accept everything, filtered in the ISR
        twai_ll_set_tec(hw, 0);
        twai_ll_set_rec(hw, 0);
        twai_ll_set_err_warn_lim(hw, 96);
        twai_ll_set_bus_timing(hw, tm.brp, tm.sjw, tm.tseg1, tm.tseg2, false);
        twai_ll_set_clkout(hw, 0);
        twai_ll_set_enabled_intrs(hw, kIntrMask);
        (void)twai_ll_get_and_clear_intrs(hw);

        setupPins(tx_pin, rx_pin);
        pins_on_ = true;
        tx_pin_ = tx_pin;
        rx_pin_ = rx_pin;

        if (esp_intr_alloc(twai_periph_signals[0].irq_id, WB_TWAI_INTR_FLAGS,
                           &TwaiBus::isr, this, &intr_) != ESP_OK) {
            failStart("TWAI interrupt allocation failed");
            return false;
        }

        // Leave reset mode: the controller joins the bus.
        twai_ll_set_mode(hw, false, false, false);
        twai_ll_set_tec(hw, 0);
        twai_ll_set_rec(hw, 0);
        (void)twai_ll_get_and_clear_intrs(hw);

        link_.store(LINK_UP, std::memory_order_release);
        hw_up_ = true;
        state_ = RUNNING;
        esp_intr_enable(intr_);
        twai_ll_exit_reset_mode(hw);
        return true;
    }

    // Not part of the CanPort interface, but useful for explicit shutdown.
    void stop() {
        if (hw_up_) {
            hw_up_ = false;
            if (intr_ != nullptr) {
                esp_intr_disable(intr_);
            }
            twai_dev_t* hw = TWAI_LL_GET_HW(0);
            twai_ll_enter_reset_mode(hw);                   // halts any TX
            twai_ll_set_enabled_intrs(hw, 0);
            (void)twai_ll_get_and_clear_intrs(hw);
            twai_ll_set_mode(hw, true, false, false);
        }
        teardown();
        state_ = OFF;
    }

    const char* why() const override {
        return why_;
    }

    // Non-blocking TX. The frame is copied into a software slot; the ISR feeds
    // the single hardware TX buffer. false = all kTxSlots are still pending.
    bool send(const dcan::Frame& fr) override {
        if (state_ != RUNNING || !hw_up_) {
            return false;
        }
        if (fr.len > 8) {
            return false; // ESP32-S3 supports Classical CAN, not CAN FD.
        }

        bool ok = false;
        portENTER_CRITICAL(&mux_);
        if (tx_count_ < kTxSlots) {
            TxEntry& e = tx_ring_[(tx_head_ + tx_count_) % kTxSlots];
            e.id = fr.id & 0x1FFFFFFFUL;
            e.len = fr.len;
            memset(e.data, 0, sizeof(e.data));
            if (fr.len != 0) {
                memcpy(e.data, fr.data, fr.len);
            }
            ++tx_count_;
            kickTx();
            ok = true;
        }
        portEXIT_CRITICAL(&mux_);
        return ok;
    }

    // Non-blocking RX. Frames are copied out of the hardware FIFO by the ISR.
    bool receive(dcan::Frame& fr) override {
        if (!hw_up_ || state_ == OFF || state_ == FAILED) {
            return false;
        }

        const uint32_t tail = rx_tail_.load(std::memory_order_relaxed);
        const uint32_t head = rx_head_.load(std::memory_order_acquire);
        if (head == tail) {
            return false;
        }
        fr = rx_ring_[tail & (kRxQueueDepth - 1)];
        rx_tail_.store(tail + 1, std::memory_order_release);
        return true;
    }

    // Call periodically from a task (e.g. the main flight-control service).
    // This function never waits for bus recovery.
    void service(uint32_t now_ms) override {
        if (!hw_up_ || state_ == FAILED || state_ == OFF) {
            return;
        }

        if (static_cast<uint32_t>(now_ms - check_ms_) < kServicePeriod) {
            return;
        }
        check_ms_ = now_ms;

        twai_dev_t* hw = TWAI_LL_GET_HW(0);
        const uint32_t status = twai_ll_get_status(hw);

        const uint32_t t = twai_ll_get_tec(hw);
        const uint32_t r = twai_ll_get_rec(hw);
        tec_ = (t > 255) ? 255 : static_cast<uint8_t>(t);
        rec_ = (r > 255) ? 255 : static_cast<uint8_t>(r);

        // Safety net in case the Bus-Off interrupt was not seen.
        if (link_.load(std::memory_order_acquire) == LINK_UP &&
            (status & TWAI_LL_STATUS_BS) && (status & TWAI_LL_STATUS_ES)) {
            portENTER_CRITICAL(&mux_);
            if (link_.load(std::memory_order_relaxed) == LINK_UP) {
                enterBusOff();
            }
            portEXIT_CRITICAL(&mux_);
        }

        const uint8_t link = link_.load(std::memory_order_acquire);
        if (link == LINK_BUSOFF) {
            state_ = BUS_OFF;
            // Request recovery once: leaving reset mode starts the
            // 128 x 11 recessive bit sequence. Not repeated while it runs.
            portENTER_CRITICAL(&mux_);
            if (link_.load(std::memory_order_relaxed) == LINK_BUSOFF) {
                link_.store(LINK_RECOVERING, std::memory_order_release);
                twai_ll_exit_reset_mode(hw);
            }
            portEXIT_CRITICAL(&mux_);
            return;
        }

        if (link == LINK_RECOVERING) {
            state_ = BUS_OFF;
            // Normally the ISR finishes recovery; this covers a missed interrupt.
            if (!(status & TWAI_LL_STATUS_BS)) {
                portENTER_CRITICAL(&mux_);
                if (link_.load(std::memory_order_relaxed) == LINK_RECOVERING) {
                    finishRecovery();
                    kickTx();
                }
                portEXIT_CRITICAL(&mux_);
                state_ = RUNNING;
            }
            return;
        }

        // WARNING and PASSIVE are still online error states.
        state_ = RUNNING;
    }

    uint8_t state() const override {
        return state_;
    }

    uint8_t tec() const override {
        return tec_;
    }

    uint8_t rec() const override {
        return rec_;
    }

    uint32_t bus_offs() const override {
        return bus_offs_;
    }

    // RX frames lost because the software ring was full.
    uint32_t rx_dropped() const {
        return rx_dropped_;
    }

private:
    enum : uint8_t { LINK_UP = 0, LINK_BUSOFF = 1, LINK_RECOVERING = 2 };

    static constexpr uint32_t kIntrMask =
        TWAI_LL_INTR_RI | TWAI_LL_INTR_TI | TWAI_LL_INTR_EI;

    static_assert((kRxQueueDepth & (kRxQueueDepth - 1)) == 0,
                  "kRxQueueDepth must be a power of two");

    struct TxEntry {
        uint32_t id = 0;
        uint8_t len = 0;
        uint8_t data[8] = {};
    };

    struct Timing {
        uint32_t brp = 0;
        uint32_t sjw = 0;
        uint32_t tseg1 = 0;
        uint32_t tseg2 = 0;
    };

    // Bit time = 1 + tseg1 + tseg2 quanta (prop_seg folded into tseg1), 75 % sample point.
    static bool makeTiming(uint32_t bitrate, uint32_t src_hz, Timing& t) {
        t = {};
        switch (bitrate) {
            case 125000:  t.tseg1 = 11; t.tseg2 = 4; t.sjw = 3; break;
            case 250000:  t.tseg1 = 11; t.tseg2 = 4; t.sjw = 2; break;
            case 500000:  t.tseg1 = 11; t.tseg2 = 4; t.sjw = 2; break;
            case 1000000: t.tseg1 = 5;  t.tseg2 = 2; t.sjw = 1; break;
            default: return false;
        }
        const uint32_t tq = 1 + t.tseg1 + t.tseg2;
        const uint32_t div = bitrate * tq;
        if (src_hz % div != 0) {
            return false;
        }
        t.brp = src_hz / div;   // 80 MHz APB: 40 / 20 / 10 / 10
        return twai_ll_check_brp_validation(t.brp);
    }

    static void setupPins(uint8_t tx, uint8_t rx) {
        const twai_signal_conn_t& sig = twai_periph_signals[0];

        esp_rom_gpio_pad_select_gpio(rx);
        gpio_ll_pulldown_dis(&GPIO, rx);
        gpio_ll_pullup_en(&GPIO, rx);               // avoid noise if no transceiver is connected
        gpio_ll_input_enable(&GPIO, rx);
        esp_rom_gpio_connect_in_signal(rx, sig.rx_sig, false);

        esp_rom_gpio_pad_select_gpio(tx);
        esp_rom_gpio_connect_out_signal(tx, sig.tx_sig, false, false);
    }

    void releasePins() {
        if (!pins_on_) {
            return;
        }
        esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT,
                                       twai_periph_signals[0].rx_sig, false);
        esp_rom_gpio_connect_out_signal(tx_pin_, SIG_GPIO_OUT_IDX, false, false);
        gpio_ll_output_disable(&GPIO, tx_pin_);
        pins_on_ = false;
    }

    // Frees everything start() may have acquired. Safe to call repeatedly.
    void teardown() {
        if (intr_ != nullptr) {
            esp_intr_free(intr_);
            intr_ = nullptr;
        }
        releasePins();
        if (bus_on_) {
            PERIPH_RCC_ATOMIC() {
                twai_ll_enable_bus_clock(0, false);
                twai_ll_reset_register(0);
            }
            PERIPH_RCC_ATOMIC() {
                twai_ll_enable_clock(0, false);
            }
            bus_on_ = false;
        }
        if (clk_src_on_) {
            esp_clk_tree_enable_src(static_cast<soc_module_clk_t>(TWAI_CLK_SRC_DEFAULT), false);
            clk_src_on_ = false;
        }
#ifdef CONFIG_PM_ENABLE
        if (pm_lock_ != nullptr) {
            esp_pm_lock_release(pm_lock_);
            esp_pm_lock_delete(pm_lock_);
            pm_lock_ = nullptr;
        }
#endif
        if (owner_) {
            s_busy_ = false;
            owner_ = false;
        }
        resetQueues();
    }

    void failStart(const char* reason) {
        why_ = reason;
        hw_up_ = false;
        if (bus_on_) {
            twai_dev_t* hw = TWAI_LL_GET_HW(0);
            twai_ll_enter_reset_mode(hw);
            twai_ll_set_enabled_intrs(hw, 0);
            (void)twai_ll_get_and_clear_intrs(hw);
        }
        teardown();
        state_ = FAILED;
    }

    void resetQueues() {
        portENTER_CRITICAL(&mux_);
        tx_head_ = 0;
        tx_count_ = 0;
        hw_busy_ = false;
        portEXIT_CRITICAL(&mux_);
        rx_head_.store(0, std::memory_order_relaxed);
        rx_tail_.store(0, std::memory_order_relaxed);
        link_.store(LINK_UP, std::memory_order_relaxed);
    }

    // ---- everything below may run in the ISR (IRAM). mux_ must be held. ----

    // Load the oldest pending frame into the hardware TX buffer if it is idle.
    void WB_TWAI_ISR_ATTR kickTx() {
        if (hw_busy_ || tx_count_ == 0 ||
            link_.load(std::memory_order_relaxed) != LINK_UP) {
            return;
        }
        const TxEntry& e = tx_ring_[tx_head_];
        twai_ll_frame_buffer_t buf;
        for (int i = 0; i < 13; ++i) {
            buf.bytes[i] = 0;
        }
        twai_ll_format_frame_buffer(e.id, e.len, e.data, TWAI_MSG_FLAG_EXTD, &buf);
        twai_dev_t* hw = TWAI_LL_GET_HW(0);
        twai_ll_set_tx_buffer(hw, &buf);
        twai_ll_set_cmd_tx(hw);          // normal TX: retried until success or Bus-Off
        hw_busy_ = true;
    }

    void WB_TWAI_ISR_ATTR enterBusOff() {
        link_.store(LINK_BUSOFF, std::memory_order_release);
        bus_offs_ = bus_offs_ + 1;       // counted once per transition (mux_ held)
        hw_busy_ = false;                // the frame in the buffer was aborted; it stays queued
    }

    void WB_TWAI_ISR_ATTR finishRecovery() {
        link_.store(LINK_UP, std::memory_order_release);
        hw_busy_ = false;
    }

    void WB_TWAI_ISR_ATTR drainRx(twai_dev_t* hw) {
        // 64-byte FIFO: at most 64 frames; the bound also protects against a stuck counter.
        for (int n = 0; n < 64 && twai_ll_get_rx_msg_count(hw) > 0; ++n) {
            if (twai_ll_get_status(hw) & TWAI_LL_STATUS_MS) {
                twai_ll_set_cmd_release_rx_buffer(hw);   // overrun frame: drop it
                continue;
            }
            twai_ll_frame_buffer_t f;
            twai_ll_get_rx_buffer(hw, &f);
            twai_ll_set_cmd_release_rx_buffer(hw);

            // DroneCAN: Classical CAN extended data frames only.
            if (!twai_ll_frame_is_ext_format(&f) || f.rtr || f.dlc > 8) {
                continue;
            }

            const uint32_t head = rx_head_.load(std::memory_order_relaxed);
            const uint32_t tail = rx_tail_.load(std::memory_order_acquire);
            if (head - tail >= kRxQueueDepth) {
                rx_dropped_ = rx_dropped_ + 1;
                continue;
            }

            twai_frame_header_t hdr;
            twai_ll_parse_frame_header(&f, &hdr);

            dcan::Frame& out = rx_ring_[head & (kRxQueueDepth - 1)];
            out = dcan::Frame{};
            out.id = hdr.id;
            out.len = f.dlc;
            for (uint8_t i = 0; i < f.dlc; ++i) {
                out.data[i] = f.extended.data[i];
            }
            rx_head_.store(head + 1, std::memory_order_release);
        }
    }

    static void WB_TWAI_ISR_ATTR isr(void* arg) {
        static_cast<TwaiBus*>(arg)->onIsr();
    }

    void WB_TWAI_ISR_ATTR onIsr() {
        twai_dev_t* hw = TWAI_LL_GET_HW(0);

        portENTER_CRITICAL_ISR(&mux_);
        const uint32_t intr = twai_ll_get_and_clear_intrs(hw);
        const uint32_t status = twai_ll_get_status(hw);

        // Error warning interrupt: fires on any Error Status / Bus Status change.
        if (intr & TWAI_LL_INTR_EI) {
            const uint8_t link = link_.load(std::memory_order_relaxed);
            if (status & TWAI_LL_STATUS_BS) {
                // BS+ES while running = just entered Bus-Off. During recovery it is only progress.
                if ((status & TWAI_LL_STATUS_ES) && link == LINK_UP) {
                    enterBusOff();
                }
            } else if (link == LINK_RECOVERING) {
                finishRecovery();        // BS cleared: back to error active
            }
        }

        if (intr & TWAI_LL_INTR_RI) {
            drainRx(hw);
        }

        // Transmit interrupt: the TX buffer was released.
        if ((intr & TWAI_LL_INTR_TI) && hw_busy_) {
            hw_busy_ = false;
            if (status & TWAI_LL_STATUS_TCS) {
                tx_head_ = (tx_head_ + 1) % kTxSlots;
                --tx_count_;
            }                            // else: not completed, the same frame is sent again
        }

        kickTx();
        portEXIT_CRITICAL_ISR(&mux_);
    }

    const char* why_ = "";
    uint8_t state_ = OFF;
    uint8_t tec_ = 0;
    uint8_t rec_ = 0;
    volatile uint32_t bus_offs_ = 0;
    volatile uint32_t rx_dropped_ = 0;
    uint32_t check_ms_ = 0;

    volatile bool hw_up_ = false;
    bool clk_src_on_ = false;
    bool bus_on_ = false;
    bool pins_on_ = false;
    bool owner_ = false;
    uint8_t tx_pin_ = 0;
    uint8_t rx_pin_ = 0;

    intr_handle_t intr_ = nullptr;
#ifdef CONFIG_PM_ENABLE
    esp_pm_lock_handle_t pm_lock_ = nullptr;
#endif

    std::atomic<uint8_t> link_{LINK_UP};

    // RX: single producer (ISR) / single consumer (receive())
    std::atomic<uint32_t> rx_head_{0};
    std::atomic<uint32_t> rx_tail_{0};
    dcan::Frame rx_ring_[kRxQueueDepth] = {};

    // TX: protected by mux_
    TxEntry tx_ring_[kTxSlots] = {};
    uint8_t tx_head_ = 0;
    uint8_t tx_count_ = 0;
    bool hw_busy_ = false;
    portMUX_TYPE mux_ = portMUX_INITIALIZER_UNLOCKED;

    static inline bool s_busy_ = false;
};

#else

#define WB_HAS_TWAI 0

#endif // WB_PLATFORM_ESP32 && SOC_TWAI_SUPPORTED