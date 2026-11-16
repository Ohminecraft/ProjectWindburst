/*
 * This file is part of Windburst Project
 */

#pragma once
#include "../../port/platform.h"
#include "../../config/fast_code.h"

// Project interfaces
#include "motor_hw.h"
#include "dshot_direct.h"

#ifndef GPIO_MATRIX_CONST_ZERO_INPUT      // GPIO matrix "constant 0" input source
#if defined(CONFIG_IDF_TARGET_ESP32S3)
#define GPIO_MATRIX_CONST_ZERO_INPUT 0x3C
#elif defined(CONFIG_IDF_TARGET_ESP32)
#define GPIO_MATRIX_CONST_ZERO_INPUT 0x30
#else
#error "define GPIO_MATRIX_CONST_ZERO_INPUT for this chip (TRM: GPIO matrix, constant low input)"
#endif
#endif
#if !defined(RMT_SIG_OUT0_IDX) && defined(ESP32_RMT_SIG_OUT0_IDX)   // the name Betaflight's ESP32 port uses
#define RMT_SIG_OUT0_IDX ESP32_RMT_SIG_OUT0_IDX
#endif
#if !defined(RMT_SIG_IN0_IDX) && defined(ESP32_RMT_SIG_IN0_IDX)
#define RMT_SIG_IN0_IDX ESP32_RMT_SIG_IN0_IDX
#endif

// The RMT symbol memory (8 channels x 48 words on the ESP32-S3: transmitters 0..3, receivers 4..7). The address comes from the
// SDK's linker script; the SDK only declares it in a private header, so it is declared here under our own name.
extern "C" { extern volatile uint32_t wb_rmt_mem[] __asm__("RMTMEM"); }

// ============================================================================
// DShot150/300/600/1200 and ProShot1000 on the ESP32-S3 RMT peripheral, register level (the way Betaflight's ESP32 port does it).
// There is no ESP-IDF RMT or gptimer driver in the loop at all: this class owns the RMT block (bus clock, reset, clock source,
// per-channel divider, memory blocks, idle level), routes the pins through the GPIO matrix itself and runs one timer-group timer
// with its own interrupt. Each cycle the symbols are written straight into the RMT memory and all transmitters are started back
// to back: about 10 us per cycle for 4 motors. Bidirectional DShot: the pin is push-pull while the frame goes out, a timer
// interrupt right after the last bit turns it into an input and starts the receiver (see dshot_direct.h).
// One TX channel per motor (ESP32-S3: 4 TX + 4 RX => max 4 DShot motors; hexa/octo need a parallel-output backend).
//
// This class takes over the whole RMT peripheral (it resets it at begin()): nothing else may use RMT while it is running
// (no rmtInit / neopixelWrite / led_strip / IR in the same firmware), and the timer group timer kTimerGroup/kTimerIdx must be free.
//
// NOT yet confirmed on hardware: the DIRECT path, and with it bidirectional DShot.
// ============================================================================

// The hardware side of motor::DshotDirect on the ESP32-S3.
class RmtDirectPort {
public:
    static constexpr int kMaxCh = 4;
    // where a receive channel's memory block and signal sit in the group: the S3 has 4 transmit-only channels and then 4
    // receive-only ones (receive channel r = block r + 4); the plain ESP32's 8 channels each do both (r = block r).
    static constexpr int kRxOffset = RMT_LL_GET(CHANS_PER_INST) - RMT_LL_GET(TX_CANDIDATES_PER_INST);
    // the one-shot timer of the bidirectional turn-around. Group 1 / timer 0: group 0 is usually what Arduino hw timers pick first.
    static constexpr int kTimerGroup = 1;
    static constexpr int kTimerIdx = 0;
    typedef void (*AlarmFn)(void*);

    bool begin(const uint8_t* pins, int count, bool bidir, motor::Protocol proto, AlarmFn fn, void* arg, bool pullup = true) {
        end();
        count_ = count; bidir_ = bidir; fn_ = fn; arg_ = arg; pullup_ = pullup;
        fail_step_ = ""; fail_err_ = ESP_OK;
        if (count < 1 || count > kMaxCh || count > RMT_LL_GET(TX_CANDIDATES_PER_INST)
            || (kRxOffset == 0 && bidir && 2 * count > RMT_LL_GET(CHANS_PER_INST))) {
            fail_step_ = "too many motors for the RMT channels"; fail_err_ = ESP_ERR_INVALID_ARG; return false;
        }
        periph_up();
        for (uint32_t hz : {80000000u, 40000000u}) {                     // finer ticks first (DShot1200 needs ~12 ns)
            if (create(pins, hz, proto)) return true;
            teardown();                                                  // (not end(): that would forget count_ for the next try)
        }
        end();
        return false;
    }
    void end() {
        teardown();
        periph_down();
        count_ = 0;
    }

    uint32_t micros() const { return (uint32_t)esp_timer_get_time(); }
    void delay_us(uint32_t us) const { esp_rom_delay_us(us); }
    const char* failStep() const { return fail_step_; }
    esp_err_t failErr() const { return fail_err_; }
    uint32_t tick_hz() const { return tick_hz_; }

    // One shot: counter back to 0 (the reload value is 0, set once), alarm at `us`, armed. The hardware disarms the alarm when it
    // fires (auto reload is off), the interrupt only has to be cleared.
    WB_FAST void alarm_in(uint32_t us) {
        auto* h = timg();
        timer_ll_trigger_soft_reload(h, kTimerIdx);
        timer_ll_set_alarm_value(h, kTimerIdx, us);
        timer_ll_enable_alarm(h, kTimerIdx, true);
    }
    // Talking: the transmitter's signal routed to the pad again (as esp-fc EscDriverEsp32::enableTx does), output on. Listening:
    // output off. The output enable is the GPIO_ENABLE bit (OEN_SEL = 1), so gpio_ll_output_disable() really lets go of the line.
    // The input path is NOT switched (0.18.2): listen() turns it on once and it stays on, so the receiver never sees the 0 -> 1
    // step of an input being switched on (an ESP32 pad reads back the level it drives; the receiver is stopped while we talk).
    // (Before 0.8.2 the transmitter's signal was routed once and only the output enable was switched: on the board the ESC then
    // took no frame at all - the routing per switch stays.)
    WB_FAST void drive(int c) {
        if (!bidir_) { gpio_ll_output_enable(&GPIO, pin_[c]); return; }          // one-way: as in 0.6 - 0.8.1, the path known to spin motors
        esp_rom_gpio_connect_out_signal(pin_[c], tx_sig_[c], false, false);
        gpio_ll_set_output_enable_ctrl(&GPIO, pin_[c], false, false);
        gpio_ll_output_enable(&GPIO, pin_[c]);
    }
    WB_FAST void release(int c) { gpio_ll_output_disable(&GPIO, pin_[c]); }
    // the receiver hears the pin from now on, also while we drive it
    void listen(int c) { gpio_ll_input_enable(&GPIO, pin_[c]); esp_rom_gpio_connect_in_signal(pin_[c], rx_sig_[c], false); }
    WB_FAST void tx_load(int c, const uint32_t* w, int n) {
        volatile uint32_t* m = wb_rmt_mem + tx_id_[c] * SOC_RMT_MEM_WORDS_PER_CHANNEL;
        for (int i = 0; i < n; i++) m[i] = w[i];
    }
    WB_FAST void tx_start(int c) { rmt_ll_tx_reset_pointer(&RMT, tx_id_[c]); rmt_ll_tx_start(&RMT, tx_id_[c]); }
    WB_FAST void rx_start(int c) {
        const int id = rx_id_[c];
        rmt_ll_rx_set_mem_owner(&RMT, id, RMT_LL_MEM_OWNER_HW);
        rmt_ll_rx_reset_pointer(&RMT, id);
        rmt_ll_rx_enable(&RMT, id, true);
    }
    WB_FAST int rx_stop(int c, uint32_t* w, int max) {
        const int id = rx_id_[c];
        rmt_ll_rx_enable(&RMT, id, false);
        int n = (int)rmt_ll_rx_get_memory_writer_offset(&RMT, id);
        if (n < 0) n = 0;
        if (n > max) n = max;
        rmt_ll_rx_set_mem_owner(&RMT, id, RMT_LL_MEM_OWNER_SW);
        const volatile uint32_t* m = wb_rmt_mem + (id + kRxOffset) * SOC_RMT_MEM_WORDS_PER_CHANNEL;
        for (int i = 0; i < n; i++) w[i] = m[i];
        rmt_ll_rx_set_mem_owner(&RMT, id, RMT_LL_MEM_OWNER_HW);
        return n;
    }

private:
    static constexpr uint32_t kTimerHz = 1000000;                        // 1 us per count: alarm_in() takes microseconds

    // (an explicit return type: with `auto*` the uses above this line, in alarm_in(), do not compile)
#ifdef TIMER_LL_GET_HW
    static inline __attribute__((always_inline)) timg_dev_t* timg() { return TIMER_LL_GET_HW(kTimerGroup); }
#else
    static inline __attribute__((always_inline)) timg_dev_t* timg() { return kTimerGroup == 0 ? &TIMERG0 : &TIMERG1; }
#endif

    // interrupt matrix source of that timer's alarm (replaces timer_group_periph_signals[].timer_irq_id[]; S3 / classic ESP32 names)
    static constexpr int timer_irq_source() {
        return kTimerGroup == 0 ? (kTimerIdx == 0 ? ETS_TG0_T0_LEVEL_INTR_SOURCE : ETS_TG0_T1_LEVEL_INTR_SOURCE)
                                : (kTimerIdx == 0 ? ETS_TG1_T0_LEVEL_INTR_SOURCE : ETS_TG1_T1_LEVEL_INTR_SOURCE);
    }

    // Level 3 C interrupt, in IRAM (ESP_INTR_FLAG_IRAM): the flash cache may be off. fn_ must be IRAM too.
    static void IRAM_ATTR on_timer(void* user) {
        RmtDirectPort* p = (RmtDirectPort*)user;
        timer_ll_clear_intr_status(timg(), TIMER_LL_EVENT_ALARM(kTimerIdx));
        p->fn_(p->arg_);
    }

    // ---- RMT block: clocks, reset, memory access mode (the same sequence Betaflight's dshotPwmDevInit runs) ----
    // The registers' own clock gate (5.x: rmt_ll_enable_periph_clock; 6.x dropped the function, the bit is RMT.sys_conf.clk_en).
    static void regs_clock(bool en) {
#if defined(CONFIG_IDF_TARGET_ESP32S3)
        RMT.sys_conf.clk_en = en;
#else
        (void)en;                                                  // (the other chips: no such gate to set)
#endif
    }
    void periph_up() {
        if (up_) return;
        int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));      // the bus clock / reset macros want it in scope
        rmt_ll_enable_bus_clock(0, true);
        rmt_ll_reset_register(0);                                  // resets the WHOLE RMT block
        regs_clock(true);
        rmt_ll_enable_mem_access_nonfifo(&RMT, true);              // direct memory access, no FIFO window
        rmt_ll_mem_force_power_on(&RMT);
        rmt_ll_set_group_clock_src(&RMT, 0, RMT_CLK_SRC_DEFAULT, 1, 0, 0);   // APB 80 MHz on the S3; channel dividers come after
        rmt_ll_enable_group_clock(&RMT, true);
        up_ = true;
    }
    void periph_down() {
        if (!up_) return;
        rmt_ll_enable_group_clock(&RMT, false);
        regs_clock(false);
        {
            int __DECLARE_RCC_ATOMIC_ENV __attribute__((unused));
            rmt_ll_enable_bus_clock(0, false);
        }
        up_ = false;
    }

    // ---- the one-shot timer: a bare timer group timer, no gptimer driver ----
    // The timer group is NOT reset here: TIMG0/TIMG1 also hold the watchdogs (task WDT, interrupt WDT). Every register the alarm
    // needs is written below, so nothing depends on the old state.
    bool timer_up() {
        auto* h = timg();
        uint32_t src_hz = 0;
        if ((fail_err_ = esp_clk_tree_src_get_freq_hz((soc_module_clk_t)GPTIMER_CLK_SRC_DEFAULT, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &src_hz)) != ESP_OK) {
            fail_step_ = "timer clock frequency"; return false;
        }
        const uint32_t div = src_hz / kTimerHz;
        if (div < 2 || div > 65536) { fail_step_ = "timer prescaler"; fail_err_ = ESP_ERR_NOT_SUPPORTED; return false; }
        
        timer_ll_enable_counter(h, kTimerIdx, false);
        timer_ll_enable_alarm(h, kTimerIdx, false);
        timer_ll_enable_intr(h, TIMER_LL_EVENT_ALARM(kTimerIdx), false);
        timer_ll_clear_intr_status(h, TIMER_LL_EVENT_ALARM(kTimerIdx));
        timer_ll_set_clock_source(kTimerGroup, kTimerIdx, GPTIMER_CLK_SRC_DEFAULT);
        timer_ll_enable_clock(kTimerGroup, kTimerIdx, true);
        timer_ll_set_clock_prescale(h, kTimerIdx, div);
        timer_ll_set_count_direction(h, kTimerIdx, GPTIMER_COUNT_UP);
        timer_ll_enable_auto_reload(h, kTimerIdx, false);          // one shot
        timer_ll_set_reload_value(h, kTimerIdx, 0);                // alarm_in() only has to trigger the reload
        timer_ll_trigger_soft_reload(h, kTimerIdx);
        if ((fail_err_ = esp_intr_alloc(timer_irq_source(), ESP_INTR_FLAG_LEVEL3 | ESP_INTR_FLAG_IRAM, on_timer, this, &intr_)) != ESP_OK) {
            fail_step_ = "esp_intr_alloc (timer)"; return false;   // level 3: ahead of UART / SPI / USB, the ESC answers 30 us after the frame
        }
        timer_ll_enable_intr(h, TIMER_LL_EVENT_ALARM(kTimerIdx), true);
        timer_ll_enable_counter(h, kTimerIdx, true);
        timer_on_ = true;
        return true;
    }
    void timer_down() {
        if (!timer_on_) return;
        auto* h = timg();
        timer_ll_enable_alarm(h, kTimerIdx, false);
        timer_ll_enable_intr(h, TIMER_LL_EVENT_ALARM(kTimerIdx), false);
        timer_ll_enable_counter(h, kTimerIdx, false);
        timer_ll_clear_intr_status(h, TIMER_LL_EVENT_ALARM(kTimerIdx));
        if (intr_) { esp_intr_free(intr_); intr_ = nullptr; }
        timer_on_ = false;
    }

    // Gives the pins and channels back; leaves the RMT block and count_ alone (begin() retries with another tick rate).
    void teardown() {
        timer_down();
        if (!up_) return;
        for (int c = 0; c < kMaxCh; c++) {
            if (!used_[c]) continue;
            const int t = tx_id_[c];
#if SOC_RMT_SUPPORT_TX_ASYNC_STOP
            rmt_ll_tx_stop(&RMT, t);
#endif
            rmt_ll_tx_reset_pointer(&RMT, t);
            if (bidir_) {
                rmt_ll_rx_enable(&RMT, rx_id_[c], false);
                gpio_ll_input_disable(&GPIO, pin_[c]);
                esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ZERO_INPUT, rx_sig_[c], false);
            }
            gpio_ll_output_disable(&GPIO, pin_[c]);
            esp_rom_gpio_connect_out_signal(pin_[c], SIG_GPIO_OUT_IDX, false, false);
            gpio_ll_set_output_enable_ctrl(&GPIO, pin_[c], true, false);   // output enable back to the peripheral
            gpio_ll_pullup_dis(&GPIO, pin_[c]);
            used_[c] = false;
        }
    }

    bool create(const uint8_t* pins, uint32_t hz, motor::Protocol proto) {
        // tick rate: the group source clock divided by the channel divider (1..256), exactly what the driver would have picked
        uint32_t src_hz = 0;
        if ((fail_err_ = esp_clk_tree_src_get_freq_hz((soc_module_clk_t)RMT_CLK_SRC_DEFAULT, ESP_CLK_TREE_SRC_FREQ_PRECISION_CACHED, &src_hz)) != ESP_OK) {
            fail_step_ = "RMT clock frequency"; return false;
        }
        if (hz > src_hz || src_hz % hz || src_hz / hz > 256) { fail_step_ = "RMT tick rate"; fail_err_ = ESP_ERR_NOT_SUPPORTED; return false; }
        const uint32_t div = src_hz / hz;
        tick_hz_ = hz;

        // Fixed channel plan. S3: transmitter c = channel c, receiver c = receive channel c (block c + 4). Plain ESP32: channels do
        // both, so with bidirectional the receivers take 0..n-1 and the transmitters n..2n-1.
        for (int c = 0; c < count_; c++) {
            if (pins[c] == 255) { fail_step_ = "motor pin not set"; fail_err_ = ESP_ERR_INVALID_ARG; return false; }
            pin_[c] = pins[c];
            rx_id_[c] = c;
            tx_id_[c] = (kRxOffset == 0 && bidir_) ? count_ + c : c;
        }

        const uint32_t idle_ticks = (uint32_t)(((uint64_t)hz * motor::reply_bit_ns(proto) * 8) / 1000000000ull);
        uint32_t filter_ticks = (uint32_t)(((uint64_t)src_hz * (motor::reply_bit_ns(proto) / 4)) / 1000000000ull);   // glitches shorter than a quarter bit; counted in source clocks
        if (filter_ticks > 255) filter_ticks = 255;

        for (int c = 0; c < count_; c++) {
            const int t = tx_id_[c];
            const int pin = pin_[c];
            // GPIO matrix signal indices, consecutive per channel (S3: OUT0..3 for the transmitters, IN0..3 for the receivers;
            // classic ESP32: OUT0..7 / IN0..7). Cached in RAM: drive() runs in the timer interrupt.
            tx_sig_[c] = (uint16_t)(RMT_SIG_OUT0_IDX + t);
            rx_sig_[c] = bidir_ ? (uint16_t)(RMT_SIG_IN0_IDX + rx_id_[c]) : 0;

            // transmitter: one 48 word block, single shot, no carrier, no interrupts (the registers are ours, nothing takes an IRQ)
            rmt_ll_tx_set_channel_clock_div(&RMT, t, div);
            rmt_ll_tx_set_mem_blocks(&RMT, t, 1);
            rmt_ll_tx_enable_carrier_modulation(&RMT, t, false);
            rmt_ll_tx_enable_loop(&RMT, t, false);
            rmt_ll_tx_fix_idle_level(&RMT, t, bidir_ ? 1 : 0, true);
            rmt_ll_enable_interrupt(&RMT, RMT_LL_EVENT_TX_MASK(t) | RMT_LL_EVENT_TX_ERROR(t), false);
            rmt_ll_clear_interrupt_status(&RMT, RMT_LL_EVENT_TX_MASK(t) | RMT_LL_EVENT_TX_ERROR(t));
#if !defined(CONFIG_IDF_TARGET_ESP32)
            RMT.chnconf0[t].conf_update_chn = 1;                           // divider, memory size and idle level valid before the first frame (the plain ESP32 takes them at once)
#endif
            if (bidir_) {
                const int r = rx_id_[c];
                rmt_ll_rx_set_channel_clock_div(&RMT, r, div);
                rmt_ll_rx_set_mem_blocks(&RMT, r, 1);
                rmt_ll_enable_interrupt(&RMT, RMT_LL_EVENT_RX_MASK(r) | RMT_LL_EVENT_RX_ERROR(r), false);
                rmt_ll_clear_interrupt_status(&RMT, RMT_LL_EVENT_RX_MASK(r) | RMT_LL_EVENT_RX_ERROR(r));
                rmt_ll_rx_set_filter_thres(&RMT, r, filter_ticks);
                rmt_ll_rx_enable_filter(&RMT, r, true);
                rmt_ll_rx_set_idle_thres(&RMT, r, idle_ticks);
                rmt_ll_rx_set_mem_owner(&RMT, r, RMT_LL_MEM_OWNER_HW);
                rmt_ll_rx_enable(&RMT, r, false);
            }

            // pad: GPIO function, transmitter signal through the matrix. The idle level above is already latched, so the pad
            // does not glitch low when it gets connected.
            esp_rom_gpio_pad_select_gpio(pin);
            gpio_ll_pulldown_dis(&GPIO, pin);
            if (bidir_ && pullup_) gpio_ll_pullup_en(&GPIO, pin);     // the line idles high while the ESC has it
            else gpio_ll_pullup_dis(&GPIO, pin);                      // (resistors on the board do that: motors.ext_pullup)
            esp_rom_gpio_connect_out_signal(pin, tx_sig_[c], false, false);
            used_[c] = true;
            drive(c);
            if (bidir_) listen(c);                                    // input path on once, it stays on (see drive())
        }
        tx_ready_ = true;
        if (bidir_ && !timer_up()) return false;
        return true;
    }

    int tx_id_[kMaxCh] = {}, rx_id_[kMaxCh] = {};
    uint8_t pin_[kMaxCh] = {};
    bool used_[kMaxCh] = {};
    uint16_t tx_sig_[kMaxCh] = {}, rx_sig_[kMaxCh] = {};
    intr_handle_t intr_ = nullptr;
    AlarmFn fn_ = nullptr; void* arg_ = nullptr;
    int count_ = 0; bool bidir_ = false, pullup_ = true, up_ = false, timer_on_ = false, tx_ready_ = false;
    uint32_t tick_hz_ = 80000000;
    const char* fail_step_ = ""; esp_err_t fail_err_ = ESP_OK;
};

class DshotHw : public MotorHw {
public:
    ~DshotHw() override { end(); }
    void set_pullup(bool internal) override { pullup_ = internal; }
    const char* name() const override {
        const char* base = proto_ == motor::PROTO_PROSHOT1000 ? "ProShot1000/RMT" : bidir_ ? "DShot/RMT, bidirectional" : "DShot/RMT";
        const char* note = note_[0] ? note_ : (proto_ == motor::PROTO_PROSHOT1000 && wanted_bidir_) ? "bidirectional needs DShot" : "";
        if (!*note) return base;
        snprintf(name_, sizeof(name_), "%s (%s)", base, note); return name_;
    }
    const char* note() const { return note_; }      // what the start-up check found / why bidirectional DShot is off
    WB_FAST bool bidirectional() const override { return bidir_; }
    motor::HwStats stats() const override {
        motor::HwStats s;
        const auto& d = direct_.stats();
        s.frames = d.frames; s.skipped = d.skipped; s.late_switch = d.late_switch; s.replies = d.replies; s.garbled = d.garbled;
        s.no_start = d.no_start; s.bad_bits = d.bad_bits;
        return s;
    }
    bool rx_responsive(int slot) const override {
        return direct_.responsive(slot);
    }

    bool begin(const uint8_t* pins, int count, motor::Protocol proto, uint16_t, bool bidirectional) override {
        end();
        if (!motor::is_dshot(proto) || count < 1 || count > kMaxCh) return false;
        proto_ = proto; count_ = count; wanted_bidir_ = bidirectional;
        note_[0] = 0;
        bidir_ = bidirectional && motor::is_dshot_wire(proto);
        if (bidir_) {
            // bidirectional: set up, then prove on the board that every pin carries the frames and is heard by its receiver.
            // Anything wrong: one-way DShot instead (the motors must still spin and beep), and the boot report says why.
            if (port_.begin(pins, count, true, proto, on_alarm, this, pullup_) && direct_.begin(port_, count, proto, true)) {
                for (int c = 0; c < count; c++) {
                    int words = 0; const uint16_t want = motor::dshot_packet(0, false, true);
                    const uint32_t seen = direct_.loopback(c, 0, words);
                    if (seen == want) continue;
                    if (seen == decltype(direct_)::kLoopNothing) snprintf(note_, sizeof(note_), "bidirectional OFF: start-up check, the receiver of motor %d heard nothing (%d words)", c + 1, words);
                    else if (seen == decltype(direct_)::kLoopGarbled) snprintf(note_, sizeof(note_), "bidirectional OFF: start-up check, motor %d: %d words, not a DShot frame", c + 1, words);
                    else snprintf(note_, sizeof(note_), "bidirectional OFF: start-up check, motor %d sent 0x%04x, heard 0x%04x", c + 1, (unsigned)want, (unsigned)seen);
                    break;
                }
                if (!note_[0]) { snprintf(note_, sizeof(note_), "start-up check OK on %d pin%s, %s pull-up", count, count == 1 ? "" : "s", pullup_ ? "internal" : "external"); return true; }
            } else snprintf(note_, sizeof(note_), "bidirectional OFF: %s failed (%s)", port_.failStep(), esp_err_to_name(port_.failErr()));
            port_.end(); bidir_ = false;
        }
        if (port_.begin(pins, count, false, proto, on_alarm, this) && direct_.begin(port_, count, proto, false)) return true;
        snprintf(note_, sizeof(note_), "%s failed (%s)", port_.failStep(), esp_err_to_name(port_.failErr()));
        port_.end();
        return false;
    }

    WB_FAST void write(const motor::Frame& f) override {
        if (!f.send) return;
        direct_.send(f.value, f.telem_request);
    }

    WB_FAST bool poll_reply(int slot, uint32_t& gcr20) override {
        if (bidir_) return direct_.take_reply(slot, gcr20);
        (void)slot; (void)gcr20; return false;
    }

private:
    static constexpr int kMaxCh = 4;                                     // ESP32-S3: 4 RMT transmitters

    static void IRAM_ATTR on_alarm(void* self) { ((DshotHw*)self)->direct_.on_alarm(); }
    void end() {
        port_.end();
    }

    RmtDirectPort port_;
    motor::DshotDirect<RmtDirectPort> direct_;
    motor::Protocol proto_ = motor::PROTO_DSHOT300;
    char note_[100] = {}; mutable char name_[140] = {};
    int count_ = 0; bool bidir_ = false, wanted_bidir_ = false, pullup_ = true;
};